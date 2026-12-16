// Copyright 2020 Western Digital Corporation or its affiliates.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <cstdint>
#include <string_view>
#include <vector>
#include <array>
#include <algorithm>
#include <unordered_map>
#include <iostream>
#include <string>
#include <cassert>

namespace WdRiscv
{

  /// Physical memory attribute. An instance of this is typically associated with a
  /// section of the address space.
  class Pma
  {
  public:

    friend class PmaManager;

    enum Attrib
      {
       None = 0, Read = 1, Write = 2, Exec = 4, Idempotent = 8,
       AmoOther = 0x10,  // for amo add/min/max
       AmoSwap = 0x20, AmoLogical = 0x40, AmoCas = 0x80,
       MemMapped = 0x200, Rsrv = 0x400,
       Io = 0x800, Cacheable = 0x1000,
       MisalOk = 0x2000, // True if misaligned access supported.
       MisalAccFault = 0x4000, // Set if misaligned generates access fault.
       Mapped = Exec | Read | Write,
       AmoArith = AmoSwap | AmoOther | AmoLogical,
       Amo = AmoArith,
       Default = Read | Write | Exec | Idempotent | Amo | Rsrv | MisalOk
      };

    /// Default constructor: No access allowed, no-mmr, no-atomic.
    Pma(Attrib a = None)
      : attrib_(a)
    { }

    /// Return true if associated address region is mapped (accessible
    /// for read, write, or execute).
    bool isMapped() const
    { return attrib_ & Mapped; }

    /// Return true if region has memory mapped register(s).
    bool hasMemMappedReg() const
    { return attrib_ & MemMapped; }

    /// Return true if idempotent region (non-IO region).
    bool isIdempotent() const
    { return attrib_ & Idempotent; }

    /// Return true if cacheable region.
    bool isCacheable() const
    { return attrib_ & Cacheable; }

    bool isNonCacheable() const
    { return not isCacheable(); }

    bool isNc() const
    { return not isCacheable(); }

    /// Return true if readable (load instructions allowed) region.
    bool isRead() const
    { return attrib_ & Read; }

    /// Return true if writeable (store instructions allowed) region.
    bool isWrite() const
    { return attrib_ & Write; }

    /// Return true if executable (fetch allowed) region.
    bool isExec() const
    { return attrib_ & Exec; }

    /// Return true if atomic instructions are allowed.
    bool isAmo() const
    { return attrib_ & Amo; }

    /// Return true if lr/sc instructions are allowed.
    bool isRsrv() const
    { return attrib_ & Rsrv; }

    /// Return true if IO region.
    bool isIo() const
    { return attrib_ & Io; }

    /// Return true if misaligned data access is supported in this region.
    bool isMisalignedOk() const
    { return attrib_& MisalOk; }

    /// Return true if misaligned access generates a misaligned
    /// exception in this region.
    bool misalOnMisal() const
    { return not (attrib_ & MisalAccFault); }

    /// Return true if misaligned access generates an access fault
    /// exception in this region.
    bool accessFaultOnMisal() const
    { return (attrib_ & MisalAccFault); }

    /// Return true if this object has the same attributes as the
    /// given object.
    bool operator== (const Pma& other) const
    { return attrib_ == other.attrib_; }

    /// Return true if this object has different attributes from those
    /// of the given object.
    bool operator!= (const Pma& other) const
    { return attrib_ != other.attrib_; }

    /// Enable given attribute in this PMA. Enabling None has no effect.
    void enable(Attrib a)
    { attrib_ |= a; }

    /// Disable given attribute in this PMA. Disabling None has no effect.
    void disable(Attrib a)
    { attrib_ &= ~a; }

    /// Return true if this PMA has the given attribute. If given value
    /// is the or of multiple attributes, then all attributes must be
    /// present in this PMA.
    bool hasAttrib(Attrib a) const
    { return (attrib_ & a) == a; }

    /// Return an integer represenation of the attributes. For now,
    /// just return as-is, could modify later.
    uint32_t attributesToInt() const
    { return attrib_; }

    /// Return the misaligned-atomic-granule for this region.
    uint32_t misalAtomicGranule() const
    { return mag_; }

    /// Set the misaligned-atomic-granule for this region. Set to zero to disable. If
    /// non-zero, the granule must be a power of 2 smaller than or equal to 64.
    void setMisalAtomicGranule(uint32_t g)
    {
      if (g > 64 or ((g -1) & g) != 0)
        return;
      mag_ = g;
    }

    /// Convert given string to a Pma object. Return true on success return false if
    /// string does not contain a valid attribute names.  Valid names: none, read, write,
    /// execute, idempotent, amo, mem_mapped, rsrv, io.
    static bool stringToAttrib(std::string_view str, Attrib& attrib)
    {
      static const std::unordered_map<std::string_view, Attrib> stringToAttrib = {
        { "none", Pma::None },
        { "read", Pma::Read },
        { "write", Pma::Write },
        { "exec", Pma::Exec },
        { "idempotent", Pma::Idempotent },
        { "amoswap", Pma::AmoSwap },
        { "amological", Pma::AmoLogical },
        { "amoother", Pma::AmoOther },
        { "amoarithmetic", Pma::AmoArith },
        { "amocas", Pma::AmoCas },
        { "amo", Pma::AmoArith },
        { "mem_mapped", Pma::MemMapped },
        { "rsrv", Pma::Rsrv },
        { "io", Pma::Io },
        { "cacheable", Pma::Cacheable },
        { "misal_ok", Pma::MisalOk },
        { "misal_acc_fault", Pma::MisalAccFault }
      };

      auto iter = stringToAttrib.find(str);
      if (iter != stringToAttrib.end())
        {
          attrib = iter->second;
          return true;
        }

      attrib = Pma::None;
      return false;
    }

    static std::string attributesToString(uint32_t attrib)
    {
      std::string result;

      result += (attrib & Pma::None)? "none," : "";
      result += (attrib & Pma::Read)? "read," : "";
      result += (attrib & Pma::Write)? "write," : "";
      result += (attrib & Pma::Exec)? "exec," : "";
      result += (attrib & Pma::Idempotent)? "idempotent," : "";
      result += (attrib & Pma::AmoOther)? "amoother," : "";
      result += (attrib & Pma::AmoSwap)? "amoswap," : "";
      result += (attrib & Pma::AmoCas)? "amocas," : "";
      result += (attrib & Pma::AmoLogical)? "amological," : "";
      result += (attrib & Pma::MemMapped)? "memmapped," : "";
      result += (attrib & Pma::Rsrv)? "rsrv," : "";
      result += (attrib & Pma::Io)? "io," : "";
      result += (attrib & Pma::Cacheable)? "cacheable," : "";
      result += (attrib & Pma::MisalOk)? "misalok," : "";
      result += (attrib & Pma::MisalAccFault)? "misalaccfault," : "";
      return result;
    }

  private:

    uint32_t attrib_ = 0;
    uint32_t mag_ = 0;     // Misaligned atomic granule.
  };


  /// Memory mapped registers.
  class MmRegs
  {
  public:

    friend class PmaManager;
  
    /// Define a region of memory mapped registers.
    void defineRegion(uint64_t firstAddr, uint64_t lastAddr)
    {
      memMappedRanges_.emplace_back(firstAddr, lastAddr);
    }

    /// Define a memory mapped register.
    bool defineRegister(uint64_t addr, uint64_t mask, unsigned size, Pma pma)
    {
      if (size != 4 and size != 8)
        return false;

      if ((addr & (size - 1)) != 0)
        return false;   // Not aligned.

      MemMappedReg mmr {.mask_ = mask, .size_ = size, .pma_ = pma};
      memMappedRegs_[addr] = mmr;

      // Maintain a small set of coalesced address blocks mirroring the
      // registered MMRs. The config registers MMRs in ascending, contiguous
      // order with a uniform size/pma per range, so adjacent registrations
      // merge into one block. These blocks let isMemMappedReg()/memMappedPma()
      // answer from a handful of ranges instead of probing the (potentially
      // huge) per-word hash table on every access to an MMR-flagged region.
      if (not mmrBlocks_.empty())
        {
          auto& b = mmrBlocks_.back();
          if (size == b.size_ and addr == b.high_ + b.size_ and pma == b.pma_)
            {
              b.high_ = addr;
              return true;
            }
        }

      mmrBlocks_.push_back({addr, addr, size, pma});
      return true;
    }

    /// Return the mask of the MMR at the given address. Return an all-ones mask if the
    /// addr is not associated with an MMR.
    uint64_t getMask(uint64_t addr) const
    {
      auto iter = memMappedRegs_.find(addr);
      if (iter == memMappedRegs_.end())
        return ~uint64_t(0);
      return iter->second.mask_;
    }

    /// Return true if the given address is a that of an MMR.
    bool isRegisterAddr(uint64_t addr) const
    {
      // Equivalent to probing memMappedRegs_ at the word-aligned address (for
      // 4-byte MMRs) and the double-word-aligned address (for 8-byte MMRs), but
      // served from the small coalesced block list to avoid hashing a large
      // per-word table. Each block has a uniform register size.
      const uint64_t wa = (addr >> 2) << 2;   // Word aligned.
      const uint64_t da = (addr >> 3) << 3;   // Double-word aligned.
      return std::ranges::any_of(mmrBlocks_, [wa, da](const MemMappedBlock& b) {
          const uint64_t a = (b.size_ == 8) ? da : wa;
          return a >= b.low_ and a <= b.high_;
        });
    }

  protected:

    void reset()
    {
      for (auto& kv  : memMappedRegs_)
        kv.second.value_ = 0;
    }

    bool checkWrite(uint64_t addr, unsigned size) const
    {
      unsigned mask = size - 1;
      if ((addr & mask) != 0)
        return false;   // Not aligned.

      addr = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(addr);
      if (iter != memMappedRegs_.end())
        return true;

      addr = (addr >> 3) << 3;  // Make double-word aligned.
      return memMappedRegs_.find(addr) != memMappedRegs_.end();
    }

    bool checkRead(uint64_t addr, unsigned size) const
    {
      unsigned mask = size - 1;
      if ((addr & mask) != 0)
        return false;   // Not aligned.

      addr = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(addr);
      if (iter != memMappedRegs_.end())
        return true;

      addr = (addr >> 3) << 3;  // Make double-word aligned.
      return memMappedRegs_.find(addr) != memMappedRegs_.end();
    }

    bool pokeByte(uint64_t addr, uint8_t value)
    {
      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(aa);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t shift = (addr - aa) * 8;
      uint64_t mask = uint64_t(0xff) << shift;  // Byte mask
      uint64_t shiftedValue = uint64_t(value) << shift;

      uint64_t& mmrv = iter->second.value_;  // MMR value

      mmrv = (mmrv & ~mask) | shiftedValue;
      return true;
    }

    Pma getPma(Pma pma, uint64_t addr) const
    {
      // addr is word-aligned by the caller. All MMRs in a block share one pma,
      // so the block list gives the same result as probing memMappedRegs_ at
      // the word- or double-word-aligned address, without hashing.
      const uint64_t da = (addr >> 3) << 3;   // Double-word aligned.
      for (const auto& b : mmrBlocks_)
        {
          const uint64_t a = (b.size_ == 8) ? da : addr;
          if (a >= b.low_ and a <= b.high_)
            return b.pma_;
        }
      return pma;
    }

    bool overlaps(uint64_t start, uint64_t end) const
    {
      return std::any_of(memMappedRanges_.begin(), memMappedRanges_.end(),
          [start, end] (const auto& region) {
            auto [low, high] = region;
            if (end >= low && start <= high)
              return true;
            return false;
          });
    }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr does not fall in a memory-mapped register.
    bool readReg(uint64_t addr, uint8_t& value) const
    {
      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(aa);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t mmrv = iter->second.value_;  // MMR value
      uint64_t offset = addr - aa;
      value = mmrv >> (offset*8);
      return true;
    }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr is not half-word aligned or does not fall in a
    /// memory-mapped register.
    bool readReg(uint64_t addr, uint16_t& value) const
    {
      if ((addr & 1) != 0)
        return false;  // Not half-word aligned.

      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(aa);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t mmrv = iter->second.value_;  // MMR value
      uint64_t offset = addr - aa;
      value = mmrv >> (offset*8);
      return true;
    }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr is not word aligned or does not fall in a
    /// memory-mapped register.
    bool readReg(uint64_t addr, uint32_t& value) const
    {
      if ((addr & 3) != 0)
        return false;  // Not word aligned.

      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(addr);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t mmrv = iter->second.value_;  // MMR value
      uint64_t offset = addr - aa;
      value = mmrv >> (offset*8);
      return true;
    }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr is not double-word aligned or is not that of a
    /// memory-mapped register.
    bool readReg(uint64_t addr, uint64_t& value) const
    {
      if ((addr & 7) != 0)
        return false;   // Not double-word aligned.

      auto iter = memMappedRegs_.find(addr);
      if (iter == memMappedRegs_.end())
        return false;

      value = iter->second.value_;

      if (iter->second.size_ == 4)
        {
          // Loaded least sig 4 bytes from a word MMR, see if we can load most sig 4 bytes.
          addr += 4;
          iter = memMappedRegs_.find(addr);
          if (iter != memMappedRegs_.end())
            value |= iter->second.value_ << 32;
        }

      return true;
    }

    /// Set the value of the byte of the memory mapped regiser at addr to the given value
    /// returning true if addr is valid. Return false if addr does not fall in a memory
    /// mapped reg.
    bool writeReg(uint64_t addr, uint8_t value)
    {
      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(aa);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t shift = (addr - aa) * 8;
      uint64_t mask = uint64_t(0xff) << shift;  // Byte mask
      uint64_t shiftedValue = uint64_t(value) << shift;

      uint64_t& mmrv = iter->second.value_;  // MMR value
      uint64_t mmrm = iter->second.mask_;    // MMR mask
      mask = mask & mmrm;

      mmrv = (mmrv & ~mask) | (shiftedValue & mask);
      return true;
    }

    /// Set the value of the half-word of the memory mapped regiser at addr to the given
    /// value returning true if addr is valid. Return false if addr does not fall in a
    /// memory mapped reg or if addr is not half-word aligned.
    bool writeReg(uint64_t addr, uint16_t value)
    {
      if ((addr & 1) != 0)
        return false;  // Not half-word aligned.

      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(aa);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t shift = (addr - aa) * 8;
      uint64_t mask = uint64_t(0xffff) << shift;  // Half-word mask
      uint64_t shiftedValue = uint64_t(value) << shift;

      uint64_t& mmrv = iter->second.value_;  // MMR value
      uint64_t mmrm = iter->second.mask_;    // MMR mask
      mask = mask & mmrm;

      mmrv = (mmrv & ~mask) | (shiftedValue & mask);
      return true;
    }

    /// Set the value of the word of the memory mapped regiser at addr to the given
    /// value returning true if addr is valid. Return false if addr does not fall in a
    /// memory mapped reg or if addr is not word aligned.
    bool writeReg(uint64_t addr, uint32_t value)
    {
      if ((addr & 3) != 0)
        return false;  // Not word aligned.

      uint64_t aa = (addr >> 2) << 2;  // Make word aligned.
      auto iter = memMappedRegs_.find(aa);
      if (iter == memMappedRegs_.end())
        {
          aa = (addr >> 3) << 3;  // Make double-word aligned.
          iter = memMappedRegs_.find(aa);
          if (iter == memMappedRegs_.end())
            return false;
        }

      uint64_t shift = (addr - aa) * 8;
      uint64_t mask = uint64_t(0xffffffff) << shift;  // Word mask
      uint64_t shiftedValue = uint64_t(value) << shift;

      uint64_t& mmrv = iter->second.value_;  // MMR value
      uint64_t mmrm = iter->second.mask_;    // MMR mask
      mask = mask & mmrm;

      mmrv = (mmrv & ~mask) | (shiftedValue & mask);
      return true;
    }

    /// Set the value of the the memory mapped regiser(s) overlapping addr to the given
    /// value returning true if addr is valid. Return false if addr does not fall in a
    /// memory mapped reg or if addr is not double-word aligned.
    bool writeReg(uint64_t addr, uint64_t value)
    {
      if ((addr & 7) != 0)
        return false;   // Not double-word aligned.

      auto iter = memMappedRegs_.find(addr);
      if (iter == memMappedRegs_.end())
        return false;

      uint64_t& mmrv = iter->second.value_;  // MMR value
      uint64_t mmrm = iter->second.mask_;    // MMR mask

      mmrv = value & mmrm;

      if (iter->second.size_ == 4)
        {
          // Wrote least sig 4 bytes into a word MMR, see if we can write most sig 4 bytes.
          addr += 4;
          iter = memMappedRegs_.find(addr);
          if (iter != memMappedRegs_.end())
            {
              value >>= 32;
              uint64_t& mmrv2 = iter->second.value_;
              uint64_t mmrm2 = iter->second.mask_;
              auto mask = uint64_t(0xffffffff);
              mask = mask & mmrm2;
              mmrv2 = (mmrv2 & ~mask) | (value & mask);
            }
        }

      return true;
    }

  private:

    struct MemMappedReg
    {
      uint64_t value_ = 0;
      uint64_t mask_ = ~uint64_t(0);
      unsigned size_ = 4;
      Pma pma_;
    };

    /// A contiguous run of registered memory-mapped registers sharing the same
    /// size and pma. Used for fast membership / pma queries (see mmrBlocks_).
    struct MemMappedBlock
    {
      uint64_t low_ = 0;     // Address of first MMR in block.
      uint64_t high_ = 0;    // Address of last MMR in block (inclusive).
      unsigned size_ = 4;    // Register size (4 or 8); uniform within block.
      Pma pma_;              // PMA shared by all MMRs in block.
    };

    std::unordered_map<uint64_t, MemMappedReg> memMappedRegs_;
    std::vector<std::pair<uint64_t, uint64_t>> memMappedRanges_;
    std::vector<MemMappedBlock> mmrBlocks_;   // Coalesced MMR address ranges.
  };


  /// Physical memory attribute manager. One per memory. Shared
  /// among cores and harts. Physical memory attributes apply to
  /// word-aligned regions as small as 1 word (but are expected to be
  /// applied to a small number of large regions).
  class PmaManager
  {
  public:

    friend class Memory;

    /// For architecture coverage.
    enum AccessReason { None, Fetch, LdSt };

    /// Constructor.
    PmaManager(uint64_t memorySize)
      : memSize_(memorySize)
    {
      noAccessPma_.enable(Pma::Attrib::MisalOk);
      regions_.reserve(64);
    }


    /// Destructor.
    ~PmaManager() = default;

    /// Associate given memory mapped registers object with this PmaManager.
    void attachMmr(MmRegs* mmr)
    {
      assert(mmr);
      mmRegs_ = mmr;
    }

    /// Return the physical memory attribute associated with the the given address. Return
    /// an unmapped attribute if the given address is out of memory range.
    Pma getPma(uint64_t addr) const
    {
      // Babylon PMA_address_match: a physical address at or above 2^PA_WIDTH never matches
      // an entry.
      if (bbl_ and beyondPhysAddrWidth(addr))
        return addr >= memSize_ ? noAccessPma_ : defaultPma_;

      // Fast path: a recently matched region usually covers this access.
      PmaCache& cache = pmaCache();
      if (not cache.overlap_)
        for (unsigned i = 0; i < cache.count_; ++i)
          {
            const CacheEntry& e = cache.entries_.at(i);
            if (regionMatches(e.region, addr))
              return e.region.pma_;
          }

      // Search regions in order. Return first matching.
      for (unsigned ix = 0; ix < regions_.size(); ++ix)
        {
          const auto& region = regions_.at(ix);
          if (not region.valid_)
            continue;

          bool match = region.overlaps(addr);
          if (region.addrMask_ != ~uint64_t(0))
            match = (addr & region.addrMask_) == (region.firstAddr_ & region.addrMask_);
          if (not match)
            continue;

          if (region.pma_.hasMemMappedReg())
            return memMappedPma(region.pma_, addr);
          if (not cache.overlap_)
            insertPmaCache(cache, region, ix);
          return region.pma_;
        }

      if (addr >= memSize_)
        return noAccessPma_;
      return defaultPma_;  // rwx amo rsrv idempotent misalok
    }

    struct PmaTrace
    {
      unsigned ix_;
      uint64_t addr_;
      uint64_t baseAddr_;
      uint64_t lastAddr_;
      AccessReason reason_;
    };

    /// Similar to getPma but updates trace associated with each PMA entry
    Pma accessPma(uint64_t addr) const
    {
#ifndef FAST_SLOPPY
      // Babylon PMA_address_match: a physical address at or above 2^PA_WIDTH never matches
      // an entry.
      if (bbl_ and beyondPhysAddrWidth(addr))
        return addr >= memSize_ ? noAccessPma_ : defaultPma_;

      // Fast path: a recently matched region usually covers this access. When
      // PMA tracing is on we still emit the same trace record on a cache hit.
      PmaCache& cache = pmaCache();
      if (not cache.overlap_)
        for (unsigned i = 0; i < cache.count_; ++i)
          {
            const CacheEntry& e = cache.entries_.at(i);
            if (regionMatches(e.region, addr))
              {
                if (trace_)
                  pmaTrace_.push_back({e.ix, addr, e.region.firstAddr_,
                                       e.region.lastAddr_, reason_});
                return e.region.pma_;
              }
          }

      // Search regions in order. Return first matching.
      for (unsigned ix = 0; ix < regions_.size(); ++ix)
        {
          const auto& region = regions_.at(ix);
          if (not region.valid_)
            continue;

          bool match = region.overlaps(addr);
          if (region.addrMask_ != ~uint64_t(0))
            match = (addr & region.addrMask_) == (region.firstAddr_ & region.addrMask_);
          if (not match)
            continue;

          if (trace_)
            pmaTrace_.push_back({ix, addr, region.firstAddr_, region.lastAddr_, reason_});
          if (region.pma_.hasMemMappedReg())
            return memMappedPma(region.pma_, addr);
          if (not cache.overlap_)
            insertPmaCache(cache, region, ix);
          return region.pma_;
        }
#endif

      if (addr >= memSize_)
        return noAccessPma_;
      return defaultPma_;  // rwx amo rsrv idempotent misalok
    }

    /// Set the PMA of the ith region to the given PMA.
    void setRegionPma(unsigned i, Pma pma)
    {
      regions_.at(i).pma_ = pma;
      onRegionsChanged();
    }

    /// Return true if the given address falls in one of the valid regions defined in this
    /// manager.
    bool overlaps(uint64_t addr) const
    {
      return std::ranges::any_of(regions_, [addr](const Region& region) {
          return region.valid_ and regionMatches(region, addr);
        });
    }

    /// Used for tracing to determine if an address matches multiple PMAs.
    bool matchMultiplePma(uint64_t addr) const
    {
      bool hit = false;
      for (const auto& region : regions_)
        {
          auto addr2 = addr & region.addrMask_;
          if (region.valid_ and region.overlaps(addr2))
            {
              if (hit)
                return true;
              hit = true;
            }
        }
      return false;
    }

    /// Define/re-define a physical memory attribute region at given index ix (indices are
    /// 0 to n-1 where n is the region count). Regions are checked in order order (if an
    /// address is covered by multiple regions, then the first defined region
    /// applies. Return true on success.
    bool defineRegion(unsigned ix, uint64_t firstAddr, uint64_t lastAddr, Pma pma)
    {
      if (ix >= 128)
        return false;  // Arbitrary limit.

      uint64_t addrMask = ~uint64_t(0);
      Region region{firstAddr, lastAddr, addrMask, pma, true};

      if (ix >= regions_.size())
        regions_.resize(ix + 1);
      regions_.at(ix) = region;

      // If definition comes from config file, remember memory mapped address range.
      if (pma.hasMemMappedReg())
        mmRegs_->defineRegion(firstAddr, lastAddr);

      onRegionsChanged();
      return true;
    }

    /// Mark entry at given index as invalid.
    void invalidateEntry(unsigned ix)
    {
      if (ix >= 128)
        return;  // Arbitrary limit.
      if (ix >= regions_.size())
        regions_.resize(ix + 1);
      regions_.at(ix).valid_ = false;
      onRegionsChanged();
    }

    /// Return the number of defined regions.
    unsigned regionCount() const
    { return regions_.size(); }

    /// Define a memory mapped register. Return true on success and false if size is not 4
    /// or 8 or if the address is not word/double-word aligned.
    bool defineMemMappedReg(uint64_t addr, uint64_t mask, unsigned size, Pma pma)
    {
      return mmRegs_->defineRegister(addr, mask, size, pma);
    }

    /// Return mask associated with the word-aligned word at the given
    /// address.  Return 0xffffffff if no mask was ever associated
    /// with given address.
    uint64_t getMemMappedMask(uint64_t addr) const
    {
      return mmRegs_->getMask(addr);
    }

    /// Return true if given address is whitin a memory mapped register.
    bool isMemMappedReg(uint64_t addr) const
    {
      return mmRegs_->isRegisterAddr(addr);
    }

    /// Enable misaligned data access in default PMA.
    void enableMisalignedData(bool flag)
    {
      if (flag)
        {
          defaultPma_.enable(Pma::Attrib::MisalOk);
          noAccessPma_.enable(Pma::Attrib::MisalOk);
        }
      else
        {
          defaultPma_.disable(Pma::Attrib::MisalOk);
          noAccessPma_.disable(Pma::Attrib::MisalOk);
        }
    }

    /// Clear the default PMA (no access).
    void clearDefaultPma()
    { defaultPma_.attrib_ = Pma::Attrib::None; }

    /// Enable given attributes in the default PMA.
    void enableInDefaultPma(Pma::Attrib a)
    { defaultPma_.enable(a); }

    /// Set the default PMA.
    void setDefaultPma(Pma pma)
    { defaultPma_ = pma; }

    /// Define the misaligned-amo-granule in the default PMA.
    void setDefaultMisalAmoGranule(unsigned g)
    {
      defaultPma_.setMisalAtomicGranule(g);
    }

    /// Return true if the given range [start,end] overlaps a memory mapped register.
    bool overlapsMemMappedRegs(uint64_t start, uint64_t end) const
    {
      return mmRegs_->overlaps(start, end);
    }

    const std::vector<PmaTrace>& getPmaTrace() const
    { return pmaTrace_; }

    void clearPmaTrace()
    { pmaTrace_.clear(); }

    void enableTrace(bool flag)
    { trace_ = flag; }

    /// This is to differentiate fetch from ld/st accesses.
    void setAccReason(AccessReason reason)
    { reason_ = reason; }

    /// Print current pma map matching a particular address.
    void printPmas(std::ostream& os, uint64_t address) const
    {
      auto pma = getPma(address);
      auto region = getRegion(address);
      if (region.valid_)
        {
          os << std::hex;
          os << "base addr: 0x" << region.firstAddr_ << "\n";
          os << "last addr: 0x" << region.lastAddr_ << "\n";
          os << std::dec;
        }
      os << "attributes: " << Pma::attributesToString(pma.attrib_) << "\n";
    }

    /// Print current pma map.
    void printPmas(std::ostream& os) const
    {
      for (size_t i = 0; i < regions_.size(); ++i)
        {
          os << "Region " << i << '\n';
          const auto& region = regions_.at(i);
          printRegion(os, region);
          os << '\n';
        }
    }

    /// Mark region as having memory mapped registers if it overlapps such registers.
    void updateMemMappedAttrib(unsigned ix)
    {
      auto& region = regions_.at(ix);
      if (mmRegs_->overlaps(region.firstAddr_, region.lastAddr_))
        region.pma_.enable(Pma::Attrib::MemMapped);
      onRegionsChanged();
    }

    /// Define an address mask for the region having the given index: A physical address
    /// will match the region if it falls within it and if the masked address equals the
    /// masked starting address of the region.
    void setAddressMask(unsigned ix, uint64_t mask)
    {
      if (not addressMasksOn_)
        return;
      auto& region = regions_.at(ix);
      region.addrMask_ = mask;
      onRegionsChanged();
    }

    void enableAddressMasks(bool flag)
    {
      addressMasksOn_ = flag;
      if (not flag)
        for (auto& region : regions_)
          region.addrMask_ = ~uint64_t(0);
      onRegionsChanged();
    }

    /// Unpack the value of a PMACFG CSR. Return true on success and false if value is not
    /// valid in which case low, high, mask, and pma are left intact.
    bool unpackPmacfg(uint64_t val, uint64_t& low, uint64_t& high,
                      uint64_t& mask, Pma& pma)
    {
      // Recover n = log2 of size.
      uint64_t n = sizeBits(val);
      if (n > 0 and n < 12)
        return false;

      // Default: misaligned load/store allowed everywhere. This does not apply to AMO/LR/SC.
      unsigned attrib = Pma::Attrib::MisalOk;

      if (isRead(val))  attrib |= Pma::Attrib::Read;
      if (isWrite(val)) attrib |= Pma::Attrib::Write;
      if (isExec(val))  attrib |= Pma::Attrib::Exec;

      // FIX : Support io channel0 and channel1
      bool io = memType(val) != 0;
      bool cacheable = isCacheable(val);
      unsigned atype = amoType(val);
      if (io)
        {
          attrib |= Pma::Attrib::Io;
          attrib &= ~Pma::Attrib::MisalOk;       // No misaligned access in IO region.
          attrib |= Pma::Attrib::MisalAccFault;  // Misal access triggers access fault.
        }
      else
        {
          // Regular memory.
          attrib |= Pma::Attrib::Idempotent;

          // Process AMO attribues for cachable parts.
          if (cacheable)
            {
              if (bbl_)
                if (atype == 0 or atype == 1 or atype == 2)
                  return false;  // Reserved values.

              attrib |= Pma::Attrib::Cacheable;
              attrib |= Pma::Attrib::Rsrv;

              if (bbl_)
                {
                  attrib |= Pma::Attrib::AmoSwap;
                  attrib |= Pma::Attrib::AmoLogical;
                  attrib |= Pma::Attrib::AmoArith;
                  // attrib |= Pma::Attrib::AmoCas;  // Temporarily disabpled for back compat
                }
              else if (atype == 1)  attrib |= Pma::Attrib::AmoSwap;
              else if (atype == 2)  attrib |= Pma::Attrib::AmoLogical;
              else if (atype == 3)  attrib |= Pma::Attrib::AmoArith;
            }
        }

      if (bbl_)
        {
          // Process AMO attributes for for io/nc regions.
          if (io or not cacheable)
            {
              // Treat reserve-non-eventual as rsrv to match RTL.
              if (atype == 2 or atype == 3)
                {
                  bool rsrvOk = io ? rsrvInIo_ : rsrvInNc_;
                  if (rsrvOk)
                    attrib |= Pma::Attrib::Rsrv;
                }

              if (atype == 1 or atype == 3)
                {
                  bool amoOk = io ? amoInIo_ : amoInNc_;
                  if (amoOk)
                    {
                      attrib |= Pma::Attrib::AmoSwap;
                      attrib |= Pma::Attrib::AmoLogical;
                      attrib |= Pma::Attrib::AmoArith;
                      // attrib |= Pma::Attrib::AmoCas;  // Temporarily disabpled for back compat
                    }
                }
            }
        }

      pma = Pma(Pma::Attrib(attrib));

      // Misaligned atomics in cacheable main memory follow the configured granule, if any.
      if (cacheable and not io and pmacfgMisalAtomicGranule_)
        pma.setMisalAtomicGranule(pmacfgMisalAtomicGranule_);

      // Recover base address: Bits 55:12
      uint64_t addr = (val << 8) >> 8;  // Clear most sig 8 bits of value.
      low = (addr >> n) << n;  // Clear least sig n bits.
      high = ~uint64_t(0);
      mask = ~uint64_t(0);
      if (n < 56)
        {
          high = low;
          high |= (uint64_t(1) << n) - 1; // Set bits 0 to n-1
          mask = (mask << n) & ((uint64_t(1) << paWidth_) - 1);
        }

      return true;
    }

    /// Set the physical address width in bits.
    void setPhysAddrWidth(unsigned width)
    { paWidth_ = width; }

    /// Return true if given value is a legal PMACFG value.
    bool isLegalPmacfg(uint64_t val) const
    {
      uint64_t n = sizeBits(val);
      if (n > 0 and n < 12)
        return false;

      // Should we return true if invalid (size == 0) ignoring the remaining bits?
      // Spec does not say.
      // if (n == 0)
      //   return true;

      bool read = isRead(val);
      bool write = isWrite(val);
      bool exec = isExec(val);
      bool cacheable = isCacheable(val);
      bool coherent = isCoherent(val);

      bool io = memType(val) != 0;

      unsigned amo = amoType(val);

      if (io)
        {
          if (write and !read and !exec)
            return false;
          if (amo != 0)
            if (not amoInIo_)
              return false;   // IO region must have amo-none unless configured otherwise.
          if (write and not read)
            return false;  // Cannot have write without read.
          if (not bbl_)
            if (coherent)
              return false;  // IO routing constraint.
        }
      else
        {
          // Either RWX or no access.
          unsigned count = read + write + exec;
          if (count != 0 and count != 3)
            return false;

          if (cacheable)
            {
              if (amo != 3)
                return false;   // Cacheable must be amo-arithmetic.
              if (not bbl_)
                if (not coherent)
                  return false;
            }
          else
            { 
              if (amo != 0)
                if (not amoInNc_)
                  return false;   // Non cachable region must have amo-none unless configured otherwise.
            }
        }

      return true;
    }

    /// Return true if the given PMACFG value is valid (an invalid value will not
    /// match any address). A value is valid if the size field is non-zero.
    static bool isValidPmacfg(uint64_t val)
    { return (val >> 58) != 0; }

    /// Legalize the value of a PMACFG CSR: Modify next to make it legal. Use prev to
    /// retain fields that are illegal in next.
    uint64_t legalizePmacfg(uint64_t prev, uint64_t next) const
    { return isLegalPmacfg(next) ? next : prev; }

    /// Enable/disable AMO instructions in non-cacheable regions.
    ///
    /// Non-cachable regions must have amo-none (no amo supprt) if this method is called
    /// with flag=false; otherwise, they can have any amo type.
    void setAmoInNc(bool flag)
    { amoInNc_ = flag; }

    /// Return true if AMO instructions may be executed in non-cachable regions.
    bool amoInNc() const
    { return amoInNc_; }

    /// Enable/disable AMO instructions in IO regions.
    ///
    /// IO regions must have amo-none (no amo supprt) if this method is called with
    /// flag=false; otherwise, they can have any amo type.
    void setAmoInIo(bool flag)
    { amoInIo_ = flag; }

    /// Return true if AMO instructions may be executed in IO regions.
    bool amoInIo() const
    { return amoInIo_; }

    /// Enable LR/SC instructions in IO regions.
    void setRsrvInIo(bool flag)
    { rsrvInIo_ = flag; }

    /// Return true if LR/SC instructions are allowed in IO regions.
    bool rsrvInIo() const
    { return rsrvInIo_; }

    /// Enable LR/SC instructions in non-cacheable regions.
    void setRsrvInNc(bool flag)
    { rsrvInNc_ = flag; }

    /// Return true if LR/SC instructions are allowed in non-cacheable regions.
    bool rsrvInNc() const
    { return rsrvInNc_; }

    /// Set the misaligned-atomic granule given to the cacheable regions that a PMACFG
    /// CSR defines. Zero (the default) gives them none, so every misaligned atomic
    /// faults. Return false if g is neither zero nor a power of 2 no larger than 64.
    bool setPmacfgMisalAtomicGranule(unsigned g)
    {
      if (g > 64 or ((g - 1) & g) != 0)
        return false;
      pmacfgMisalAtomicGranule_ = g;
      return true;
    }

    /// Return the misaligned-atomic granule of the cacheable regions that a PMACFG CSR
    /// defines, or zero if they have none.
    unsigned pmacfgMisalAtomicGranule() const
    { return pmacfgMisalAtomicGranule_; }

    /// Return true if read will be successful if tried.
    bool checkRead(uint64_t address, unsigned readSize) const
    {
      Pma pma1 = getPma(address);
      if (not pma1.isRead())
	return false;

      if (address & (readSize - 1))  // If address is misaligned
	{
          Pma pma2 = getPma(address + readSize - 1);
          if (not pma2.isRead())
            return false;
	}

      // Memory mapped region accessible only with word-size read.
      if (pma1.hasMemMappedReg() and isMemMappedReg(address))
	return checkRegisterRead(address, readSize);

      return true;
    }

    /// Return true if write will be successful if tried. Do not write.
    bool checkWrite(uint64_t address, unsigned writeSize) const
    {
      Pma pma1 = getPma(address);
      if (not pma1.isWrite())
	return false;

      if (address & (writeSize - 1))  // If address is misaligned
	{
          Pma pma2 = getPma(address + writeSize - 1);
          if (not pma2.isWrite())
            return false;
	}

      // Memory mapped region accessible only with word-size write.
      if (pma1.hasMemMappedReg() and isMemMappedReg(address))
	return checkRegisterWrite(address, writeSize);

      return true;
    }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr does not fall in a memory-mapped register.
    bool readRegister(uint64_t addr, uint8_t& value) const
    { return mmRegs_->readReg(addr, value); }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr is not half-word aligned or does not fall in a
    /// memory-mapped register.
    bool readRegister(uint64_t addr, uint16_t& value) const
    { return mmRegs_->readReg(addr, value); }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr is not word aligned or does not fall in a
    /// memory-mapped register.
    bool readRegister(uint64_t addr, uint32_t& value) const
    { return mmRegs_->readReg(addr, value); }

    /// Set value to the value of the memory mapped register at addr returning true if
    /// addr is valid. Return false if addr is not double-word aligned or is not that of a
    /// memory-mapped register.
    bool readRegister(uint64_t addr, uint64_t& value) const
    { return mmRegs_->readReg(addr, value); }

    /// Set the value of the byte of the memory mapped regiser at addr to the given value
    /// returning true if addr is valid. Return false if addr does not fall in a memory
    /// mapped reg.
    bool writeRegister(uint64_t addr, uint8_t value)
    { return mmRegs_->writeReg(addr, value); }

    /// Set the value of the half-word of the memory mapped regiser at addr to the given
    /// value returning true if addr is valid. Return false if addr does not fall in a
    /// memory mapped reg or if addr is not half-word aligned.
    bool writeRegister(uint64_t addr, uint16_t value)
    { return mmRegs_->writeReg(addr, value); }

    /// Set the value of the word of the memory mapped regiser at addr to the given
    /// value returning true if addr is valid. Return false if addr does not fall in a
    /// memory mapped reg or if addr is not word aligned.
    bool writeRegister(uint64_t addr, uint32_t value)
    { return mmRegs_->writeReg(addr, value); }

    /// Set the value of the the memory mapped regiser(s) overlapping addr to the given
    /// value returning true if addr is valid. Return false if addr does not fall in a
    /// memory mapped reg or if addr is not double-word aligned.
    bool writeRegister(uint64_t addr, uint64_t value)
    { return mmRegs_->writeReg(addr, value); }

    /// Temporary: Enable Babylon version of the PMA spec. Eventually this will be the
    /// default.
    void enableBabylon(bool flag)
    { bbl_ = flag; }

  protected:

    /// Reset (to zero) all memory mapped registers.
    void resetMemMapped()
    { mmRegs_->reset(); }

    /// Return true if write is allowed.
    bool checkRegisterWrite(uint64_t addr, unsigned size) const
    { return mmRegs_->checkWrite(addr, size); }

    /// Return true if read is allowed.
    bool checkRegisterRead(uint64_t addr, unsigned size) const
    { return mmRegs_->checkRead(addr, size); }

    /// Similar to writeRgister but no masking is applied to value.
    bool pokeRegisterByte(uint64_t addr, uint8_t value)
    { return mmRegs_->pokeByte(addr, value); }

    /// Return the memory mapped register PMA associated with the given address or the
    /// given PMA if address does not correspond to a memory mapped register.  Address is
    /// expected to be word aligned.
    Pma memMappedPma(Pma pma, uint64_t addr) const
    { return mmRegs_->getPma(pma, addr); }

  private:

    struct Region
    {
      bool overlaps(uint64_t addr) const
      { return addr >= firstAddr_ and addr <= lastAddr_; }

      bool overlaps(uint64_t low, uint64_t high) const
      { return high >= firstAddr_ && low <= lastAddr_; }

      uint64_t firstAddr_ = 0;
      uint64_t lastAddr_ = 0;
      uint64_t addrMask_ = ~uint64_t(0);
      Pma pma_;
      bool valid_ = false;
    };

    /// One cached region match plus its index in regions_ (for PMA trace records).
    struct CacheEntry
    {
      Region region;
      unsigned ix = 0;
    };

    /// Small per-thread cache of recently matched (non memory-mapped) regions
    /// used to avoid the linear scan over regions_ on every memory access.
    /// PmaManager is shared across hart threads, so this state is thread-local
    /// and validated against pmaGen_/this so region changes (on any thread)
    /// invalidate it. Only used when regions do not overlap, so that the first
    /// matching cached region is also the only match (preserving the
    /// first-match-wins semantics of the full scan).
    struct PmaCache
    {
      static constexpr unsigned size_ = 8;
      const PmaManager* owner_ = nullptr;
      uint64_t gen_ = ~uint64_t(0);
      bool overlap_ = false;       // Snapshot of regionsOverlap_ for this gen.
      unsigned count_ = 0;         // Number of valid entries.
      unsigned next_ = 0;          // FIFO insertion slot.
      std::array<CacheEntry, size_> entries_{};
    };

    /// Return true if region (assumed valid) matches the given address. Mirrors the
    /// predicate used in the full region scan.
    static bool regionMatches(const Region& r, uint64_t addr)
    {
      if (r.addrMask_ != ~uint64_t(0))
        return (addr & r.addrMask_) == (r.firstAddr_ & r.addrMask_);
      return addr >= r.firstAddr_ and addr <= r.lastAddr_;
    }

    /// True if the physical address has bits at or above the physical address width.
    bool beyondPhysAddrWidth(uint64_t addr) const
    {
      return paWidth_ < 64 and (addr >> paWidth_) != 0;
    }

    /// Insert a matched region (at index ix in regions_) into the per-thread
    /// cache (FIFO replacement).
    static void insertPmaCache(PmaCache& cache, const Region& r, unsigned ix)
    {
      cache.entries_.at(cache.next_) = {r, ix};
      cache.next_ = (cache.next_ + 1) % PmaCache::size_;
      if (cache.count_ < PmaCache::size_)
        ++cache.count_;
    }

    /// Return this thread's region cache, clearing it if it is stale with
    /// respect to the current region generation or belongs to another manager.
    PmaCache& pmaCache() const
    {
      static thread_local PmaCache cache;
      uint64_t gen = pmaGen_;
      if (cache.owner_ != this or cache.gen_ != gen)
        {
          cache.owner_ = this;
          cache.gen_ = gen;
          cache.overlap_ = regionsOverlap_;
          cache.count_ = 0;
          cache.next_ = 0;
        }
      return cache;
    }

    /// Return true if the match-sets of two valid regions can intersect, under the
    /// exact predicate used by regionMatches/the full scan. A masked region matches
    /// on the masked-address compare only (its interval is ignored); an unmasked
    /// region matches on its [firstAddr_, lastAddr_] interval. Note a PMAMASK CSR
    /// write (processPmamaskChange) can produce a mask whose match-set is *wider*
    /// than the region's NAPOT interval, so the interval test alone is not sound --
    /// hence the mask-aware cases below.
    static bool regionsMayOverlap(const Region& a, const Region& b)
    {
      const bool maskedA = a.addrMask_ != ~uint64_t(0);
      const bool maskedB = b.addrMask_ != ~uint64_t(0);
      if (not maskedA and not maskedB)
        return a.firstAddr_ <= b.lastAddr_ and b.firstAddr_ <= a.lastAddr_;
      if (maskedA and maskedB)
        // A common matching address exists iff the bases agree on every bit that
        // both masks constrain; bits constrained by one mask only are free to set.
        return ((a.firstAddr_ ^ b.firstAddr_) & a.addrMask_ & b.addrMask_) == 0;
      // Mixed masked/unmasked: conservatively assume they may overlap so the region
      // cache's first-match-wins fast path stays disabled for this rare combination.
      return true;
    }

    /// Recompute whether any two valid regions can match a common address and bump
    /// the generation so that per-thread caches are invalidated. Called whenever
    /// regions change. When no two regions overlap, a cached match is the unique
    /// (hence first) match, preserving the full scan's first-match-wins semantics.
    void onRegionsChanged()
    {
      bool overlap = false;
      for (size_t i = 0; i < regions_.size() and not overlap; ++i)
        {
          const auto& a = regions_.at(i);
          if (not a.valid_)
            continue;
          for (size_t j = i + 1; j < regions_.size(); ++j)
            {
              const auto& b = regions_.at(j);
              if (not b.valid_)
                continue;
              if (regionsMayOverlap(a, b))
                {
                  overlap = true;
                  break;
                }
            }
        }
      regionsOverlap_ = overlap;
      ++pmaGen_;
    }

    /// Return the Region object containing the given address. Return a no-access object
    /// if the given address is out of memory range.
    Region getRegion(uint64_t addr) const
    {
      for (const auto& region : regions_)
        if (region.valid_ and region.overlaps(addr))
          return region;

      if (addr >= memSize_)
        return { .pma_ = noAccessPma_ };
      return { .pma_ = defaultPma_ };  // rwx amo rsrv idempotent misalok
    }

    /// Print current pmp map matching a particular address.
    static void printRegion(std::ostream& os, Region region)
    {
      const auto& pma = region.pma_;
      os << "valid: " << std::hex << region.valid_ << "\n";

      if (not region.valid_)
        return;

      os << std::hex;
      os << "base addr: 0x" << region.firstAddr_ << "\n";
      os << "last addr: 0x" << region.lastAddr_ << "\n";
      os << std::dec;

      os << "attributes: " << Pma::attributesToString(pma.attrib_) << "\n";
    }

    static unsigned sizeBits(uint64_t value)
    { return value >> 58; }

    static bool isRead(uint64_t value)
    { return value & 1; }

    static bool isWrite(uint64_t value)
    { return value & 2; }

    static bool isExec(uint64_t value)
    { return value & 4; }

    static unsigned memType(uint64_t value)
    { return (value >> 3) & 3; }

    static bool isCacheable(uint64_t value)
    { return value & 0x80; }

    static bool isCoherent(uint64_t value)
    { return value & 0x100; }

    static unsigned amoType(uint64_t value)
    { return (value >> 5) & 3; }

    std::vector<Region> regions_;
    bool regionsOverlap_ = false;        // True if any two valid regions overlap.
    uint64_t pmaGen_ = 0;                // Bumped on region change to invalidate caches.
    uint64_t memSize_ = 0;
    unsigned paWidth_ = 52;              // Physical address width.

    Pma defaultPma_{Pma::Attrib::Default};
    Pma noAccessPma_{Pma::Attrib::None};

    bool amoInNc_ = false;
    bool amoInIo_ = false;

    bool rsrvInNc_ = true;
    bool rsrvInIo_ = true;

    unsigned pmacfgMisalAtomicGranule_ = 0;  // Granule of cacheable PMACFG regions.

    bool trace_ = false;  // Collect stats if true.
    mutable std::vector<PmaTrace> pmaTrace_;
    AccessReason reason_{};

    bool bbl_ = false;                   // True if Babylon version of the PMA spec.
    bool addressMasksOn_ = true;         // For test-bench to disable masking.

    MmRegs local_;
    MmRegs* mmRegs_ = &local_;
  };
}
