#pragma once

#include <cassert>
#include <unordered_map>
#include <cmath>
#include <vector>
#include <cstdint>
#include <functional>
#include <iostream>
#include <bit>

namespace TT_CACHE
{

  /// Model a generic cache. This is for MCM purposes.
  class Cache
  {
  public:

    Cache(unsigned lineSize = 64)
      : lineSize_(lineSize)
    {
      assert(lineSize > 0 and (lineSize % 8) == 0);
      lineShift_ = unsigned(std::bit_width(lineSize) - 1);  // Log2(lineSize)

      assert((1u << lineShift_) == lineSize);  // lineSize must be a power of 2.
    }

    /// Add a line to the cache. Data is obtained by calling fetchMem
    /// for the words of the line. Return true on success. Return false
    /// if any of the memory reads fails. If the line already exists,
    /// we don't do anything.
    bool addLine(uint64_t addr)
    {
      if (not memRead_)
        return false;

      uint64_t lineNum = addr >> lineShift_;
      if (data_.contains(lineNum))
        return true;
      history_.erase(lineNum);
      auto& vec = data_[lineNum];
      vec.resize(lineSize_);
      bool ok = true;
      unsigned dwords = lineSize_ / sizeof(uint64_t);
      addr = lineNum << lineShift_;
      for (unsigned i = 0; i < dwords; ++i, addr += sizeof(uint64_t))
	{
	  uint64_t val = 0;
	  ok = memRead_(addr, val) and ok;
	  unsigned j = i * sizeof(uint64_t);
	  vec.at(j) = val;
	  vec.at(j + 1) = val >> 8;
	  vec.at(j + 2) = val >> 16;
	  vec.at(j + 3) = val >> 24;
	  vec.at(j + 4) = val >> 32;
	  vec.at(j + 5) = val >> 40;
	  vec.at(j + 6) = val >> 48;
	  vec.at(j + 7) = val >> 56;
	}
      return ok;
    }

    /// Write back to memory the line containing the given address. Without
    /// rtlData the cached line is written. When exact is set, rtlData must
    /// equal the cached line, the cached line is written and false is
    /// returned on a mismatch. Otherwise the RTL keeps the line cached above
    /// the level that wrote it back, so stores taken there after the RTL
    /// copied the line are not in rtlData: memory receives the bytes of
    /// rtlData selected by rtlMask (bit i selects byte i, 0 selects all)
    /// when each of them equals the cached byte or a value that byte held
    /// since the line was last fetched or written back; if one does not, a
    /// warning is printed and the cached line is written.
    bool writebackLine(uint64_t addr, const std::vector<uint8_t>& rtlData,
                       uint64_t rtlMask = 0, bool exact = true)
    {
      if (not memWrite_)
        return false;

      if (!rtlData.empty() and rtlData.size() != lineSize_)
        {
          std::cerr << "Error: writeback line size " << rtlData.size() << " does"
                       " not match cache line size " << lineSize_ << '\n';
          return false;
        }

      uint64_t lineNum = addr >> lineShift_;

      if (not data_.contains(lineNum))
        return false;
      const auto& vec = data_.at(lineNum);
      addr = lineNum << lineShift_;

      if (rtlData.empty())
        {
          history_.erase(lineNum);
          return writeMemory(addr, vec, ~uint64_t(0));
        }

      if (rtlMask == 0)
        rtlMask = ~uint64_t(0);

      auto histIter = history_.find(lineNum);
      std::vector<unsigned> keep(lineSize_, 0);
      bool match = true;
      for (unsigned i = 0; i < lineSize_; ++i)
        {
          if (((rtlMask >> i) & 1) == 0 or rtlData.at(i) == vec.at(i))
            continue;
          bool found = false;
          if (not exact and histIter != history_.end())
            {
              const auto& past = histIter->second.at(i);
              for (size_t k = past.size(); k > 0 and not found; --k)
                if (past.at(k - 1) == rtlData.at(i))
                  {
                    keep.at(i) = past.size() - k + 1;
                    found = true;
                  }
            }
          if (not found)
            {
              std::cerr << (exact ? "Error: Failed writeback comparison" : "Warning: Writeback data not held since the last writeback")
                        << " for byte " << i << " of line 0x" << std::hex << addr
                        << " Whisper: 0x" << unsigned(vec.at(i)) << " RTL: 0x"
                        << unsigned(rtlData.at(i)) << std::dec << '\n';
              match = false;
            }
        }

      if (not match)
        {
          history_.erase(lineNum);
          bool ok = writeMemory(addr, vec, ~uint64_t(0));
          return ok and not exact;
        }

      if (histIter != history_.end())
        {
          auto& lineHist = histIter->second;
          for (unsigned i = 0; i < lineSize_; ++i)
            if ((rtlMask >> i) & 1)
              {
                auto& past = lineHist.at(i);
                past.erase(past.begin(), past.end() - keep.at(i));
              }
        }
      return writeMemory(addr, rtlData, rtlMask);
    }

    /// Remove from this cashe the line contining the given address.
    /// No-op if line is not in cache.
    void removeLine(uint64_t addr)
    {
      uint64_t lineNum = addr >> lineShift_;
      data_.erase(lineNum);
      history_.erase(lineNum);
    }

    /// Return true if the line contaning the given address is in the cache.
    bool isLineResident(uint64_t addr) const
    {
      uint64_t lineNum = addr >> lineShift_;
      return data_.contains(lineNum);
    }

    /// Read into inst the 2-bytes at the given address. Return true on success. Return
    /// false if addr + size would cross cacheline or does not exist.
    template <typename SZ>
    bool read(uint64_t addr, SZ& data) const
    {
      uint64_t lineNum = addr >> lineShift_;
      uint64_t lineNum2 = (addr + sizeof(SZ) - 1) >> lineShift_;

      if (lineNum != lineNum2)
        return false;
      if (not data_.contains(lineNum))
        return false;
      const auto& vec = data_.at(lineNum);
      unsigned byteIx = addr % lineSize_;
      if constexpr (sizeof(SZ) >= sizeof(uint8_t))
        data = vec.at(byteIx);
      if constexpr (sizeof(SZ) >= sizeof(uint16_t))
        data |= (uint16_t(vec.at(byteIx + 1)) << 8);
      if constexpr (sizeof(SZ) >= sizeof(uint32_t))
        {
          data |= (uint32_t(vec.at(byteIx + 2)) << 16);
          data |= (uint32_t(vec.at(byteIx + 3)) << 24);
        }
      if constexpr (sizeof(SZ) >= sizeof(uint64_t))
        {
          data |= (uint64_t(vec.at(byteIx + 4)) << 32);
          data |= (uint64_t(vec.at(byteIx + 5)) << 40);
          data |= (uint64_t(vec.at(byteIx + 6)) << 48);
          data |= (uint64_t(vec.at(byteIx + 7)) << 56);
        }
      return true;
    }

    /// Poke byte if given address is in the cache. Return false
    /// otherwise.
    bool poke(uint64_t addr, uint8_t byte)
    {
      uint64_t lineNum = addr >> lineShift_;
      auto iter = data_.find(lineNum);
      if (iter == data_.end())
        return false;
      unsigned byteIx = addr % lineSize_;
      auto& old = iter->second.at(byteIx);
      if (old != byte)
        {
          auto& lineHist = history_[lineNum];
          if (lineHist.empty())
            lineHist.resize(lineSize_);
          auto& past = lineHist.at(byteIx);
          if (past.size() == maxHistory_)
            past.erase(past.begin());
          past.push_back(old);
        }
      old = byte;
      return true;
    }

    /// Callback to read from memory.
    void addMemReadCallback(const std::function<bool(uint64_t, uint64_t&)>& memRead)
    { memRead_ = memRead; }

    /// Callback to write tomemory.
    void addMemWriteCallback(const std::function<bool(uint64_t, uint64_t)>& memWrite)
    { memWrite_ = memWrite; }

    /// Empty cache.
    void clear()
    { data_.clear(); history_.clear(); }

  private:

    /// Write to memory the bytes of the line at addr selected by mask.
    bool writeMemory(uint64_t addr, const std::vector<uint8_t>& line, uint64_t mask)
    {
      bool ok = true;
      unsigned dwords = lineSize_ / sizeof(uint64_t);
      for (unsigned i = 0; i < dwords; ++i, addr += sizeof(uint64_t))
        {
          unsigned j = i * sizeof(uint64_t);
          unsigned dwordMask = (mask >> j) & 0xff;
          if (dwordMask == 0)
            continue;
          uint64_t val = 0;
          if (dwordMask != 0xff)
            ok = memRead_ and memRead_(addr, val) and ok;
          for (unsigned b = 0; b < sizeof(uint64_t); ++b)
            if ((dwordMask >> b) & 1)
              {
                val &= ~(uint64_t(0xff) << (b*8));
                val |= uint64_t(line.at(j + b)) << (b*8);
              }
          ok = memWrite_(addr, val) and ok;
        }
      return ok;
    }

    unsigned lineSize_ = 64;
    unsigned lineShift_ = 6;
    std::unordered_map< uint64_t, std::vector<uint8_t>> data_{};

    /// Per line and byte, the values the byte held since the line was
    /// fetched or written back, oldest first, the current value excluded.
    static constexpr size_t maxHistory_ = 64;
    std::unordered_map< uint64_t, std::vector<std::vector<uint8_t>>> history_{};
    std::function<bool(uint64_t, uint64_t&)> memRead_;
    std::function<bool(uint64_t, uint64_t)> memWrite_;
  };

}


