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

#include <iosfwd>
#include <functional>
#include <array>
#include <unordered_map>
#include "trapEnums.hpp"
#include "Tlb.hpp"
#include "Pte.hpp"


namespace WdRiscv
{

  template <typename URV>
  class Hart;

  class PmpManager;

  class VirtMem
  {
  public:

    friend class Hart<uint32_t>;
    friend class Hart<uint64_t>;

    /// Address translation mode.
    using Mode = Tlb::Mode;

    /// Page based memory type.
    enum class Pbmt : uint32_t { None = 0, Nc = 1, Io = 2, Reserved = 3 };

    VirtMem(unsigned hartIx, unsigned pageSize, unsigned tlbSize);

    ~VirtMem() = default;

    /// Perform virtual to physical memory address translation and
    /// check for read/write/fetch access (one and only one of the
    /// read/write/exec flags must be true). Return encountered
    /// exception on failure or ExceptionType::NONE on success. Does
    /// not check for page crossing. The twoStage flag indicates
    /// that two-stage translation (hypervisor with V=1) is on.
    ExceptionCause translate(uint64_t va, PrivilegeMode pm, bool twoStage,
			     bool read, bool write, bool exec, uint64_t& gpa,
                             uint64_t& pa);

    /// Similar to translate but targeting only execute access.
    ExceptionCause translateForFetch(uint64_t va, PrivilegeMode pm, bool twoStage,
				     uint64_t& gpa, uint64_t& pa)
    { return translate(va, pm, twoStage, false, false, true, gpa, pa); }

    /// Similar to translate but targeting only read access.
    ExceptionCause translateForLoad(uint64_t va, PrivilegeMode pm, bool twoStage,
				    uint64_t& gpa, uint64_t& pa)
    {
      twoStage_ = twoStage;
      gpa = pa = va;
      return translate(va, pm, twoStage, true, false, false, gpa, pa);
    }

    /// Similar to translate but targeting only write access.
    ExceptionCause translateForStore(uint64_t va, PrivilegeMode pm, bool twoStage,
				     uint64_t& gpa, uint64_t& pa)
    {
      twoStage_ = twoStage;
      gpa = pa = va;
      return translate(va, pm, twoStage, false, true, false, gpa, pa);
    }

    /// Similar to translateForFetch but also check for page
    /// crossing. On success, gpa1/pa1 will have the physical address and
    /// gpa2/pa2 a copy of pa1 or the physical address of the subsequent
    /// page if the access crosses a page boundary. On failure, either
    /// pa1 or gpa1 will have the virtual faulting address depending on
    /// if there was a two stage translation and which stage the fail occurred.
    ExceptionCause translateForFetch2(uint64_t va, unsigned size, PrivilegeMode pm,
				      bool twoStage, uint64_t& gpa1, uint64_t& pa1,
                                      uint64_t& gpa2, uint64_t& pa2);

    /// Same as translate but targeting load or store and checking for
    /// page crossing.  On success, gpa1/pa1 will have the physical address
    /// and gpa2/pa2 a copy of pa1 or the physical address of the
    /// subsequent page if the access crosses a page boundary. On
    /// failure, either gpa1 or pa1 will have the virtual faulting address
    /// depending on if there was a two stage translation and which stage
    /// the fail occurred.
    ExceptionCause translateForLdSt2(uint64_t va, unsigned size, PrivilegeMode pm,
				     bool twoStage, bool load, uint64_t& gpa1,
                                     uint64_t& pa1, uint64_t& gpa2, uint64_t& pa2);

    /// Load version of translateForLdSt2.
    ExceptionCause translateForLoad2(uint64_t va, unsigned size, PrivilegeMode pm,
				     bool twoStage, uint64_t& gpa1, uint64_t& pa1,
                                     uint64_t& gpa2, uint64_t& pa2)
    { return translateForLdSt2(va, size, pm, twoStage, true, gpa1, pa1, gpa2, pa2); }

    /// Store version of translateForLdSt2.
    ExceptionCause translateForStore2(uint64_t va, unsigned size, PrivilegeMode pm,
				      bool twoStage, uint64_t& gpa1, uint64_t& pa1,
                                      uint64_t& gpa2, uint64_t& pa2)
    { return translateForLdSt2(va, size, pm, twoStage, false, gpa1, pa1, gpa2, pa2); }

    /// Translate for shadow stack instruction. This performs additional shadow-stack
    /// checks and converts access and page fault exceptions to store/amo exceptions.
    ExceptionCause translateForSs(uint64_t va, PrivilegeMode pm,
                                  bool twoStage, bool load, uint64_t& gpa1,
                                  uint64_t& pa1);

    /// Translate for a cache-block operation (Zicbom/Zicboz). A management
    /// operation (zero=false) translates as a read, cbo.zero as a write. Either
    /// one is an access fault on a shadow-stack page (Zicfiss: "Access to a SS
    /// page using cache-block operation (CBO.*) instructions is not permitted").
    /// Exceptions are converted to store/amo exceptions.
    ExceptionCause translateForCbo(uint64_t va, PrivilegeMode pm,
                                   bool twoStage, bool zero, uint64_t& gpa1,
                                   uint64_t& pa1);
    /// Configure regular translation (not 2-stage). This is typically called
    /// at reset and as a result of changes to the SATP CSR. The page table
    /// will be at address rootPageNum * pageSize.
    void configTranslation(Mode mode, uint32_t asid, uint64_t rootPageNum)
    {
      setMode(mode);
      setAsid(asid);
      setRootPage(rootPageNum);
      dropPteCache();   // Root/translation changed. The NAPOT record is kept: it is
                        // cleared when SATP/VSATP/HGATP change (Hart::postCsrUpdate).
    }

    /// Configure the first stage of 2-stage translation. This is typically called at
    /// reset and as a result of changes to the VSATP CSR. The page table will be at
    /// address rootPageNum * pageSize.
    void configStage1(Mode mode, uint32_t asid, uint64_t rootPageNum, bool sum)
    {
      setVsMode(mode);
      setVsAsid(asid);
      setVsRootPage(rootPageNum);
      setVsSum(sum);
      clearNapotSeen();
    }

    /// Configure the second stage of 2-stage translation. This is typically called at
    /// reset and as a result of changes to the HGATP CSR. The page table will be at
    /// address rootPageNum * pageSize.
    void configStage2(Mode mode, uint32_t vmid, uint64_t rootPageNum)
    {
      setStage2Mode(mode);
      setVmid(vmid);
      setStage2RootPage(rootPageNum);
      clearNapotSeen();
    }

    /// Set number of TLB entries.
    void setTlbSize(unsigned size)
    {
      tlb_.setTlbSize(size);
      vsTlb_.setTlbSize(size);
      stage2Tlb_.setTlbSize(size);
    }

    /// Return page size.
    unsigned pageSize() const
    { return pageSize_; }

    /// Return the address of the first byte in the page containing
    /// the given address.
    uint64_t pageStartAddress(uint64_t address) const
    { return (address >> pageBits_) << pageBits_; }

    /// Return the page number corresponding to the given address.
    uint64_t pageNumber(uint64_t addr) const
    { return addr >> pageBits_; }

    /// Debug method: Print all the entries in the page table.
    void printPageTable(std::ostream& os) const;

    /// Print all the page table entries at or below the page table
    /// page rooted at the given address. This is a helper to
    /// printPageTable.
    template <typename PTE, typename VA>
    void printEntries(std::ostream& os, uint64_t addr, const std::string& path) const;

    /// Return the number of instruction page table walks used by the last instruction
    /// address translation (this may be 0, 1, or 2 -- 0 if no translation was done (TLB
    /// hit or bare mode), 1 if instruction is in 1 page, and 2 if instruction crosses
    /// a page boundary.
    unsigned numFetchWalks() const
    { return fetchWalks_.size(); }

    /// Return the number of walks used by the last data translation.
    unsigned numDataWalks() const
    { return dataWalks_.size(); }

    /// Mark items in the modes array as supported translation modes.
    void setSupportedModes(const std::vector<Mode>& modes)
    {
      std::fill(supportedModes_.begin(), supportedModes_.end(), false);
      for (auto mode : modes)
      {
        auto ix = unsigned(mode);
        if (ix < supportedModes_.size())
          supportedModes_.at(ix) = true;
      }
    }

    /// Return true if given translation mode is supported. On construction all modes are
    /// supported but that can be modified with setSupportedModes.
    bool isModeSupported(Mode mode)
    {
      auto ix = unsigned(mode);
      return ix < supportedModes_.size() ? supportedModes_.at(ix) : false;
    }

    /// Tracing information of a page table walk. An address translation may be
    /// associated with multiple walks.
    class Walk
    {
    public:

      friend class VirtMem;

      Walk(uint64_t start = 0, Mode mode = Mode{}, bool twoStage = false, bool stage2 = false)
        : start_(start), mode_(mode), twoStage_(twoStage), stage2_(stage2)
      {
        // A walk has at most maxLevels (<= 5) entries. Reserve so the per-walk
        // push_backs never reallocate (see also VirtMem::addWalk pooling).
        addrs_.reserve(8);
        ptes_.reserve(8);
      }

      /// Return the input address (a VA, GVA, or GPA) of this walk.
      uint64_t start() const
      { return start_; }

      /// Return the result of the walk (a PA, GPA, or SPA). Return 0 if the walk
      /// encountered an exception and did not produce a translated address. If the walk
      /// corresponds to stage1 of a two-stage translation, then the result is the
      /// guest-physical-address (and not the final supervisor-physical-address).
      uint64_t result() const
      { return result_; }

      /// Return true if the walk was part of a 2-stage translation (a VS/VU privilege
      /// mode translation).
      bool isTwoStage() const
      { return twoStage_; }
          
      /// Return true if the walk is a one-stage translation (an HS/U privilege mode
      /// translation).
      bool isOneStage() const
      { return not isTwoStage(); }

      /// Return true if the walk was for a stage2 in a 2-stage translation.
      bool isStage2() const
      { return stage2_; }

      /// Return true if the walk was for stage1 in a 2-stage translation.
      bool isStage1() const
      { return twoStage_ and not stage2_; }

      /// Return true if the walk reached the leaf stage. This does not imply
      /// no-exception: The walk may have generated an exception because of permission or
      /// A/D update. Use hasException to determine whether or not the walk was
      /// successful.
      bool complete() const
      { return complete_; }

      /// Return true if the walk updated the accessed (A) bit of the leaf PTE of this
      /// walk. Not applicable if the walk encountered an exception.
      bool aUpdated() const
      { return aUpdated_; }

      /// Return true if the walk updated the dirty (D) bit of the leaf PTE of this walk.
      /// Not applicable if the walk encountered an exception.
      bool dUpdated() const
      { return dUpdated_; }

      /// Return the page based memory type of the leaf PTE in this walk. Not applicable
      /// if the walk encountered an exception.
      Pbmt pbmt() const
      { return pbmt_; }

      /// Return the address translation mode (Sv32, Sv39, ...).
      Mode mode() const
      { return mode_; }

      /// Maximum number of levels associated with the walk address translation mode. For
      /// example, if mode is Sv48, then the max levels would be 4.
      unsigned maxLevels() const
      {
        switch(mode())
          {
          case Mode::Sv32: return Pte32::levels();
          case Mode::Sv39: return Pte39::levels();
          case Mode::Sv48: return Pte48::levels();
          case Mode::Sv57: return Pte57::levels();
          default: assert(0);
          }
        return 0;
      }

      /// Return the addresses of the page table entries of this walk.
      const std::vector<uint64_t>& pteAddrs() const
      { return addrs_; }

      /// Return the values of the page table entries of this walk.
      const std::vector<uint64_t>& pteValues() const
      { return ptes_; }

      /// Return the number of entries in this walk.
      size_t size() const
      { return addrs_.size(); }

      /// Retrn the address of the ith page table entry in this walk. This is a PA for a
      /// regular walk, a GPA for a stage1 walk, and an SPA for a stage2 walk.
      uint64_t ithPteAddr(size_t i) const
      { return addrs_.at(i); }

      /// Return the SPA address of the ith stage1 entry in this walk. Valid only for a
      /// stage1 walk. Will trigger an assertion if not valid.
      uint64_t ithPteSpaAddr(size_t i) const
      {
        assert(isStage1());
        return s1Spas_.at(i);
      }

      /// Return the page size of the leaf page of this walk. This maybe a page size or a
      /// super-page size. If the walk did not reach a leaf, return the page size. For
      /// example, a 2-level Sv32 walk has a page size of 4096 (4k) while a 1-level
      /// complete walk has a page size of 4096*1024 (4M). A 1-level incomplete walk
      /// has a page size of 4096.
      uint64_t leafPageSize() const
      {
        uint64_t nominal = 4096;   // Nominal page size.
        if (not complete())
          return nominal;  // Walk did not reach a leaf.

        auto levels = unsigned(addrs_.size());
        if (levels == maxLevels())
          return nominal;  // Regular page.  TODO: account for NAPOT.

        // Super page.
        unsigned index = maxLevels() - levels;
        switch(mode())
          {
          case Mode::Sv32: return uint64_t(1) << Pte32::paPpnShift(index);
          case Mode::Sv39: return uint64_t(1) << Pte39::paPpnShift(index);
          case Mode::Sv48: return uint64_t(1) << Pte48::paPpnShift(index);
          case Mode::Sv57: return uint64_t(1) << Pte57::paPpnShift(index);
          default: assert(0);
          }
        return nominal;
      }        

      /// Return true if this walk encoutered an exception.
      bool hasException() const
      { return cause_ != ExceptionCause::NONE; }

      /// Return the cause of the exception encountered by this walk, return ExceptionCause::None
      /// if no exception was encountered.
      ExceptionCause exceptionCause() const
      { return cause_; }

      /// Return true if this is a stage1 walk and the tail PTE is valid (was successfully
      /// read).
      bool stage1TailPteValid() const
      { return s1Tail_; }

      /// Return true if data corruption was detected during this walk.
      bool dataCorrupted() const
      { return dataCorrupted_; }

      void setIthPteAddr(size_t i, uint64_t addr)
      { addrs_.at(i) = addr; }

      /// Reset this walk for reuse, retaining the capacity of its inner
      /// vectors. Equivalent in effect to constructing a fresh Walk.
      void reset(uint64_t start, Mode mode, bool twoStage, bool stage2)
      {
        start_ = start; result_ = 0; mode_ = mode;
        twoStage_ = twoStage; stage2_ = stage2;
        complete_ = aUpdated_ = dUpdated_ = s1Tail_ = dataCorrupted_ = false;
        pbmt_ = Pbmt{};
        cause_ = ExceptionCause::NONE;
        addrs_.clear(); s1Spas_.clear(); ptes_.clear();
      }

      /// Return the value of the ith page table entry in this walk. First entry traversed
      /// corresponds to i=0.
      uint64_t ithPte(size_t i) const
      { return ptes_.at(i); }

    private:

      uint64_t start_{};   // Input virtual address (VA, GVA, or GPA).
      uint64_t result_{};  // Result of translation, (PA, GPA, or SPA).
      Mode mode_{};        // Address translation mode.
      bool twoStage_{};    // True if walk is for a 2 stage translation.
      bool stage2_{};      // True if walk is for stage2 of a 2 stage translation.
      bool complete_{};    // True if translation finished (produced a result).
      bool aUpdated_{};    // True if A bit updated in leaf PTE.
      bool dUpdated_{};    // True if A bit updated in leaf PTE.
      bool s1Tail_{};      // True if stage1 walk and tail PTE successfully read.
      Pbmt pbmt_{};        // Page based memory type of leaf PTE.
      bool dataCorrupted_{}; // True if data corruption was detected during this walk.

      // Adresses of PTEs. These are PAs for a regular translation walk, GPAs for a stage1
      // walk, and SPAs for a stage2 walk.
      std::vector<uint64_t> addrs_;   // Addresses of PTEs.
      std::vector<uint64_t> s1Spas_;  // SPA addresses of stage1 PTESs, empty if not s1 walk.
      std::vector<uint64_t> ptes_;    // Values of of PTEs.
      ExceptionCause cause_{ExceptionCause::NONE};
    };

    /// Return the addresses of the instruction page table entries used by the instruction
    /// (fetch) page table walk having the given index and associated with the last
    /// executed instruction. An instruction fetch may induce multiple page table walks
    /// (see numFetchWalks). Return empty vector if the last executed instruction did not
    /// induce any instruction page table walk or if the walk index is out of bounds.
    const Walk& getFetchWalk(unsigned walkIx) const
    { return walkIx < fetchWalks_.size() ? fetchWalks_.at(walkIx) : emptyWalk_; }

    /// Data access counterpart to getFetchWalks.
    const Walk& getDataWalk(unsigned ix) const
    { return ix < dataWalks_.size() ? dataWalks_.at(ix) : emptyWalk_; }

    /// Return all the fetch page walks associated with the last executed instruction.
    /// Each entry in the returned vector corresponds to one page table walk which
    /// contains the addresses and values of the traversed PTEs as well as the start
    /// address and the result of the translation. An instruction fetch is typically
    /// associated with one walk but may have two if the instruction crosses a page
    /// boundary. In virtual mode, for a single page instruction fetch with GVA a, the
    /// walks will be:
    ///
    ///   1. Stage1 walk for addr a1  (start addr is a1, result is GPA of a1: gpa1)
    ///   2. Stage2 walks for implicit accesses in walk at 1.
    ///   3. Stage2 walk for gpa1 (start is gpa1, result is SPA of gpa1: spa1)
    ///
    ///  For a page crossing fetch, with GVAs a1 and a2 the walks will be:
    ///
    ///   1. Stage1 walk for addr a1  (start addr is a1, result is GPA of a1: gpa1)
    ///   2. Stage2 walks for implicit accesses in walk at 1.
    ///   3. Stage2 walk for gpa1 (start is gpa1, result is SPA of gpa1: spa1)
    ///   4. Stage1 walk for addr a2  (start is a2, result is GPA of a2: gpa2)
    ///   5. Stage2 walks for implicit accesses in walk at 4.
    ///   6. Stage2 walk for gpa2
    const std::vector<Walk>& getFetchWalks() const
    { return fetchWalks_; }

    /// Data access counterpart to getFetchWalks. For a scalar load/store instruction the
    /// order of the generated walks is similar to those produced by getFetchWalks.
    const std::vector<Walk>& getDataWalks() const
    { return dataWalks_; }

    void setFetchWalks(const std::vector<Walk>& walks)
    { fetchWalks_ = walks; }

    void setDataWalks(const std::vector<Walk>& walks)
    { dataWalks_ = walks; }

    /// Clear trace of page table walk
    void clearPageTableWalk()
    {
      // Recycle Walk storage into the pool so the (warm) capacity of each
      // walk's inner vectors is retained instead of being freed and
      // reallocated on the next instruction. See addWalk().
      for (auto& w : fetchWalks_)
        walkPool_.push_back(std::move(w));
      fetchWalks_.clear();
      for (auto& w : dataWalks_)
        walkPool_.push_back(std::move(w));
      dataWalks_.clear();
      clearUpdatedPtes();
      fetchPageCross_ = false;
      dataPageCross_ = false;
    }

    /// Append a walk to the given walk vector, recycling storage from the pool
    /// to avoid reallocating the walk's inner vectors on every translation.
    Walk& addWalk(std::vector<Walk>& walkVec, uint64_t start, Mode mode,
                  bool twoStage = false, bool stage2 = false)
    {
      if (walkPool_.empty())
        walkVec.emplace_back(start, mode, twoStage, stage2);
      else
        {
          walkVec.push_back(std::move(walkPool_.back()));
          walkPool_.pop_back();
          walkVec.back().reset(start, mode, twoStage, stage2);
        }
      return walkVec.back();
    }

    /// Clear extra translation information
    void clearExecInfo()
    {
      s1ImplAccTrap_ = false;
      s1ADUpdate_ = false;
      pbmt_ = Pbmt::None;
      vsPbmt_ = Pbmt::None;
      twoStage_ = false;
    }

    /// Return the effective page based memory type.
    static constexpr Pbmt effectivePbmt(bool twoStage, Mode vsMode, Pbmt vsPbmt, Pbmt pbmt)
    {
      if (twoStage)
        {
          if (vsMode != Mode::Bare and vsPbmt != Pbmt::None)
            return vsPbmt;
        }
      return pbmt;
    }

    /// Return the effective page based memory type of last translation.
    Pbmt lastEffectivePbmt() const
    { return effectivePbmt(twoStage_, vsMode_, vsPbmt_, pbmt_); }

    /// Return a string representing the page/megapage size associated with the given
    /// translation mode and the given PTE leaf level in a table walk. This should be
    /// renamed pteLeafPageSize. A level of 1 correspond to a leaf at the last possible
    /// level (longest possible walk) and to a size of 1k, larger levels correspond to
    /// super pages.
    static constexpr const char* pageSize(Mode m, uint32_t level)
    {
      return Tlb::ptePageSize(m, level);
    }

    /// Return string representing translation mode. Example: Sv32 yields "sv32".
    static constexpr std::string_view to_string(Mode mode)
    {
      using namespace std::string_view_literals;
      constexpr auto vec =
        std::array{"bare"sv, "sv32"sv, "sv?"sv, "sv?"sv, "sv?"sv, "sv?"sv,
		   "sv?"sv, "sv?"sv, "sv39"sv, "sv48"sv, "sv57"sv, "sv64"sv};
      return size_t(mode) < vec.size()? vec.at(size_t(mode)) : "sv?";
    }

    /// Set mode to the translation mode corresponding to modeStr returning true if
    /// successful. Return false leaving mode unmodified if modeStr does not correspond to
    /// a mode.
    static bool to_mode(std::string_view modeStr, Mode& mode)
    {
      static const std::unordered_map<std::string_view, Mode> map(
        { {"bare", Mode::Bare }, {"sv32", Mode::Sv32 }, {"sv39", Mode::Sv39 },
	  {"sv48", Mode::Sv48 }, {"sv57", Mode::Sv57 }, {"sv64", Mode::Sv64 } });
      auto iter = map.find(modeStr);
      if (iter != map.end())
	{
	  mode = iter->second;
	  return true;
	}
      return false;
    }

    /// Return true if given PTE is valid: Valid bit is one, reserved bits all zero, and
    /// combination of read/write/execute bits is not reserved.
    template <typename PTE>
    bool isValidPte(PTE& pte) const
    { return pte.valid()  and  (pte.read() or not pte.write())  and  not pte.reserved(rsw60t59bEnabled_); }

    template <typename PTE>
    bool isSsPte(PTE& pte) const
    { return pte.valid() and (not pte.read() and pte.write() and not pte.exec()) and
              not pte.reserved(); }

    static bool isSsPage(bool r, bool w, bool x)
    { return not r and w and not x; }

    /// Return page based memory type of last translation, only applicable if translation
    /// was successful.
    Pbmt lastPbmt() const
    { return pbmt_; }

    /// Return the VS-stage page based memory type of last translation, only applicable if
    /// translation was successful.
    Pbmt lastVsPbmt() const
    { return vsPbmt_; }

    /// Return true if the last translation was a 2-stage translation.
    bool lastTwoStage() const
    { return twoStage_; }


    /// Define callback to be used by this class to read memory.
    /// Callback args: (uint64_t addr, bool bigEndian, unsigned size, uint64_t& value)
    /// Size parameter indicates number of bytes to read (4 or 8).
    void setMemReadCallback(const std::function<bool(uint64_t, bool, unsigned, uint64_t&)>& cb)
    { memReadCallback_ = cb; }

    /// Define callback to be used by this class to write memory.
    /// Callback args: (uint64_t addr, bool bigEndian, unsigned size, uint64_t value)
    /// Size parameter indicates number of bytes to write (4 or 8).
    void setMemWriteCallback(const std::function<bool(uint64_t, bool, unsigned, uint64_t)>& cb)
    { memWriteCallback_ = cb; }
    /// Define callback to be used by this class to read memory with corruption detection.
    /// Corrupted parameter is set to true if data corruption is detected.
    void setMemReadCallbackWithCorruption(const std::function<bool(uint64_t, bool, unsigned, uint64_t&, bool&)>& cb)
    { memReadCallbackWithCorruption_ = cb; }

    /// Define callback to be used by this class to determine whether or not
    /// an address is readable. This includes PMP and PMA checks.
    void setIsReadableCallback(const std::function<bool(uint64_t)>& cb)
    { isReadableCallback_ = cb; }

    /// Define callback to be used by this class to determine whether or not
    /// an address is readable. This includes PMP and PMA checks.
    void setIsWritableCallback(const std::function<bool(uint64_t)>& cb)
    { isWritableCallback_ = cb; }

    /// Callback getter APIs
    const std::function<bool(uint64_t, bool, unsigned, uint64_t&)>& getMemReadCallback() const
    { return memReadCallback_; }

    const std::function<bool(uint64_t, bool, unsigned, uint64_t)>& getMemWriteCallback() const
    { return memWriteCallback_; }

    const std::function<bool(uint64_t, bool, unsigned, uint64_t&, bool&)>& getMemReadCallbackWithCorruption() const
    { return memReadCallbackWithCorruption_; }

    const std::function<bool(uint64_t)>& getIsReadableCallback() const
    { return isReadableCallback_; }

    const std::function<bool(uint64_t)>& getIsWritableCallback() const
    { return isWritableCallback_; }

    // =======================
    /// Enable/disable tracing of accessed page table entries.
    /// Return prior trace setting.
    bool enableTrace(bool flag)
    { bool prev = trace_; trace_ = flag; return prev; }

    /// Helper to translate methods for 2nd stage of guest address translation (guest
    /// physical address to supervisor physical address). We distinguish between final
    /// G-stage translation and PTE address translations: When isPteAddr is true, we have
    /// an implicit access from stage1 and not the final G-stage translation. If
    /// successful, spa will contain the supervisor physical address, otherwise, it will
    /// contain the guest physical address of the page table entry that faulted. If
    /// leafEntry is not null, it is set on success to the leaf (final) entry of the walk,
    /// exposing the leaf PTE's permission/attribute bits (R/W/X/G/D) and page size to the
    /// caller (e.g. the IOMMU, which surfaces them in the ATS translation completion).
    ExceptionCause stage2Translate(uint64_t gpa, PrivilegeMode priv, bool r, bool w,
				   bool x, bool isPteAddr, uint64_t& spa,
				   TlbEntry* leafEntry = nullptr);

    /// Helper to translate methods for first stage of guest address translation (guest
    /// virtual address to guest physical address). If successful, gpa will contain the
    /// guest physical address corresponding to gva; otherwise, it will contain the guest
    /// physical address of the page table entry that faulted. If leafEntry is not null, it
    /// is set on success to the leaf (final) entry of the walk, exposing the leaf PTE's
    /// permission/attribute bits (R/W/X/G/D) and page size to the caller.
    ExceptionCause stage1Translate(uint64_t gva, PrivilegeMode priv, bool read, bool write,
                                   bool exec, uint64_t& gpa, TlbEntry* leafEntry = nullptr);

    /// When true, an exception (page fault) is generated if a translation needs to update
    /// the A/D bit. When false, the A/D bits are automatically updated.
    void setFaultOnFirstAccess(bool flag)
    { faultOnFirstAccess_ = flag; }

    /// Same as above for 1st stage of a two-stage translation.
    void setFaultOnFirstAccessStage1(bool flag)
    { faultOnFirstAccess1_ = flag; }

    /// Similar to above but applies to 2nd stage translation.
    void setFaultOnFirstAccessStage2(bool flag)
    { faultOnFirstAccess2_ = flag; }

    /// Return true if last translation had a fault in translation caused by
    /// a stage 1 implicit access and false otherwise. Sets flag if attempted to update A/D bits
    /// on last stage 1 translation. This is necessary to properly write mtinst/htinst.
    /// Return true if the last translation failed with an access fault on an implicit
    /// access of the page table walk (PTE read or A/D update) as opposed to an access
    /// fault on the explicit access. Standard xtinst transformations apply only to
    /// explicit accesses.
    bool implicitAccessFault() const
    { return implAccFault_; }

    /// Clear the implicit-access-fault indication (after a trap has consumed it).
    void clearImplicitAccessFault()
    { implAccFault_ = false; }

    bool s1ImplAccTrap(bool& s1ImplicitWrite) const
    {
      s1ImplicitWrite = s1ADUpdate_;
      return s1ImplAccTrap_;
    }

    /// Return the guest physical address (GPA) used in the last translation which must be
    /// a two stage translation that makes it to stage 2 or a directly called stage 2;
    /// otherwise, the call is invalid and the returned value is 0. This is useful in
    /// getting additional information about a guest page fault.
    uint64_t getGuestPhysAddr() const
    { return s1Gpa_; }

    /// Enable/disable page-based-memory types.
    void enablePbmt(bool flag)
    { pbmtEnabled_ = flag; }

    /// Enable/disable page-based-memory types.
    void enableVsPbmt(bool flag)
    { vsPbmtEnabled_ = flag; }

    /// Enable/disable NAPOT page size (naturally aligned power of 2).
    void enableNapot(bool flag)
    { napotEnabled_ = flag; }

    /// Enable/disable Svrsw60t59b.
    void enableRsw60t59b(bool flag)
    { rsw60t59bEnabled_ = flag; }

  protected:

    // Callback member variables.
    std::function<bool(uint64_t, bool, unsigned, uint64_t&)> memReadCallback_ = nullptr;
    std::function<bool(uint64_t, bool, unsigned, uint64_t)>  memWriteCallback_ = nullptr;
    std::function<bool(uint64_t)>                            isReadableCallback_ = nullptr;
    std::function<bool(uint64_t)>                            isWritableCallback_ = nullptr;

    // New callback with corruption detection support
    std::function<bool(uint64_t, bool, unsigned, uint64_t&, bool&)> memReadCallbackWithCorruption_ = nullptr;

    template<typename T>
    bool memRead(uint64_t addr, bool bigEndian, T &data) const {
      static_assert(sizeof(T) == 4 || sizeof(T) == 8, "Unsupported type for memRead");

      const auto& corruptionCb = getMemReadCallbackWithCorruption();
      if (corruptionCb) {
        uint64_t value = 0;
        bool corrupted = false;
        bool result = corruptionCb(addr, bigEndian, sizeof(T), value, corrupted);
        if (result)
          {
            data = static_cast<T>(value);
            return true;
          }
        if (corrupted && trace_)
          {
            if (!fetchWalks_.empty())
              fetchWalks_.back().dataCorrupted_ = true;
            if (!dataWalks_.empty())
              dataWalks_.back().dataCorrupted_ = true;
          }
        data = 0;
        return false;
      }

      // Fallback to existing callback for backwards compatibility
      const auto& cb = getMemReadCallback();
      if (cb) {
        uint64_t value = 0;
        bool result = cb(addr, bigEndian, sizeof(T), value);
        if (result) {
          data = static_cast<T>(value);
        } else {
          data = 0;
        }
        return result;
      }
      data = 0;
      return false;
    }

    template<typename T>
    bool memWrite(uint64_t addr, bool bigEndian, T data) const {
      static_assert(sizeof(T) == 4 || sizeof(T) == 8, "Unsupported type for memWrite");

      const auto& cb = getMemWriteCallback();
      return cb ? cb(addr, bigEndian, sizeof(T), static_cast<uint64_t>(data)) : false;
    }

    bool isAddrReadable(uint64_t addr) const {
      const auto& cb = getIsReadableCallback();
      return cb ? cb(addr) : true;
    }

    /// Return true if address is writable. This includes PMP and PMA checks.
    bool isAddrWritable(uint64_t addr) const {
      const auto& cb = getIsWritableCallback();
      return cb ? cb(addr) : true;
    }

    // --- Page-walk PTE cache (trace-preserving) ------------------------------
    // A coherent cache of (physical PTE address) -> (value, access-ok). The page
    // table walk reads each PTE through this cache; a hit skips the memory read
    // and the PMP/PMA access checks. The walk logic is otherwise unchanged, and
    // the cache is kept coherent (invalidated on any write to a cached address;
    // flushed on sfence/satp/PMP changes), so the emitted iptw trace is
    // byte-identical to an uncached walk.
    struct PteCacheEntry { uint64_t addr = ~uint64_t(0); uint64_t value = 0; bool ok = false; };
    static constexpr unsigned pteCacheSize_ = 8192;
    static constexpr unsigned pteCacheMask_ = pteCacheSize_ - 1;

    template<typename T>
    bool readPteCached(uint64_t pteAddr, T& data)
    {
      if (not pteCacheActive_)   // Multi-hart: fall back to an uncached read.
        return isAddrReadable(pteAddr) and memRead(pteAddr, bigEndStage1_, data);
      // The key is the PTE's physical address as seen by the walk. This is
      // coherent with the write side (Memory::write observer + the A/D-update
      // invalidate) as long as a store to a PTE reports the same address -- true
      // unless page tables reside in STEE address-transformed memory (validated:
      // byte-identical with STEE enabled across gcc 20M + 10 simpoints).
      unsigned idx = unsigned(pteAddr >> 3) & pteCacheMask_;
      PteCacheEntry& e = pteCache_.at(idx);
      if (e.addr == pteAddr)
        {
          data = static_cast<T>(e.value);
          return e.ok;
        }
      bool ok = isAddrReadable(pteAddr) and memRead(pteAddr, bigEndStage1_, data);
      e.addr = pteAddr;
      e.value = data;
      e.ok = ok;
      return ok;
    }

  public:
    /// Invalidate any cached PTE overlapped by [addr, addr+size).
    void invalidatePteCache(uint64_t addr, unsigned size)
    {
      uint64_t first = addr >> 3, last = (addr + size - 1) >> 3;
      for (uint64_t s = first; s <= last; ++s)
        {
          PteCacheEntry& e = pteCache_.at(unsigned(s) & pteCacheMask_);
          if ((e.addr >> 3) == s)
            e.addr = ~uint64_t(0);
        }
    }

    /// Drop all cached PTEs without touching the NAPOT record.
    void dropPteCache()
    {
      for (auto& e : pteCache_)
        e.addr = ~uint64_t(0);
      clearNapotSeen();
    }

    /// Drop all cached PTEs and the NAPOT record (sfence/PMP/PMA changes).
    void flushPteCache()
    {
      dropPteCache();
      clearNapotSeen();
    }

    /// Enable/disable the PTE cache (and flush it). Disabled for multi-hart
    /// configurations: the write observer that invalidates the cache is bound to
    /// a single hart, so a PTE write by another hart would not be observed. When
    /// disabled the walk falls back to uncached reads.
    void setPteCacheActive(bool active)
    {
      pteCacheActive_ = active;
      flushPteCache();
    }

    /// Process table walk trace as for fetch.
    void setAccReason(bool fetch)
    { forFetch_ = fetch; }

    /// Big-endian mode of first-stage (and single-stage) implicit page-table accesses.
    bool bigEndianStage1() const
    { return bigEndStage1_; }

    /// Big-endian mode of second-stage (G-stage) implicit page-table accesses.
    bool bigEndianStage2() const
    { return bigEndStage2_; }

    /// Set the first-stage (and single-stage) implicit-access endianness.
    void setBigEndianStage1(bool be)
    { bigEndStage1_ = be; }

    /// Set the second-stage (G-stage) implicit-access endianness.
    void setBigEndianStage2(bool be)
    { bigEndStage2_ = be; }

  protected:

    /// Use exec access permission for read permission.
    void useExecForRead(bool flag)
    { xForR_ = flag; }

    /// Return true if use-exec-for-read is on.
    bool isExecForRead() const
    { return xForR_; }

    /// Helper to transAddrNoUpdate
    ExceptionCause transNoUpdate(uint64_t va, PrivilegeMode priv, bool twoStage,
				 bool read, bool write, bool exec, uint64_t& pa, bool useTlb);

    /// Translate virtual address without updating TLB or
    /// updating/checking A/D bits of PTE. Return ExceptionCause::NONE
    /// on success or fault/access exception on failure. If successful
    /// set pa to the physical address. With useTlb false, always walk
    /// the page table, so that a walk trace is produced.
    ExceptionCause transAddrNoUpdate(uint64_t va, PrivilegeMode pm, bool twoStage,
				     bool r, bool w, bool x, uint64_t& pa, bool useTlb = true);

    /// Helper to translate methods: Page table walk version 1.12.
    template <typename PTE, typename VA>
    ExceptionCause pageTableWalk(uint64_t va, PrivilegeMode pm, bool read, bool write,
				 bool exec, uint64_t& pa, TlbEntry& tlbEntry);

    /// Page table walk version 1.12 for the G stage of 2-stage
    /// address translation.
    template <typename PTE, typename VA>
    ExceptionCause stage2PageTableWalk(uint64_t va, bool read, bool write, bool exec,
                                       bool isPteAddr, uint64_t& pa, TlbEntry& tlbEntry);

    /// Page table walk version 1.12 for the VS stage of 2-stage
    /// address translation.
    template <typename PTE, typename VA>
    ExceptionCause stage1PageTableWalk(uint64_t va, PrivilegeMode pm, bool read, bool write,
				       bool exec, uint64_t& pa, TlbEntry& tlbEntry);

    /// Helper to translate methods for single stage translation. Does not use or
    /// update TLB cache. Given TLB entry is initialized so that caller may
    /// place it in the TLB.
    ExceptionCause translateNoTlb(uint64_t va, PrivilegeMode pm, bool twoStage,
				  bool r, bool w, bool x, uint64_t& pa, TlbEntry& entry);

    /// Heler to translateNoTlb.
    ExceptionCause twoStageTranslateNoTlb(uint64_t va, PrivilegeMode priv, bool read, bool write,
					  bool exec, uint64_t& pa, TlbEntry& entry);

    /// Helper to stage2Translate.
    ExceptionCause stage2TranslateNoTlb(uint64_t va, bool r, bool w, bool x,
                                        bool isPteAddr, uint64_t& pa, TlbEntry& entry);


    /// Helper to stage1Translate.
    ExceptionCause stage1TranslateNoTlb(uint64_t va, PrivilegeMode priv, bool r, bool w,
					bool x, uint64_t& pa, TlbEntry& entry);

    ExceptionCause twoStageTranslate(uint64_t va, PrivilegeMode priv, bool r, bool w,
				     bool x, uint64_t& gpa, uint64_t& pa);

    /// Set the page table root page: The root page is placed in
    /// physical memory at address root * page_size
    void setRootPage(uint64_t root)
    { rootPage_ = root; }

    /// Set the page table root page for Vs mode: The root page is
    /// placed in guest physical memory at address root * page_size
    void setVsRootPage(uint64_t root)
    { vsRootPage_ = root; }

    /// Set the page table root page for 2nd stage address translation after
    /// clearing the least significant 2 bits of the given address.
    void setStage2RootPage(uint64_t root)
    { rootPageStage2_ = (root >> 2) << 2; }

    // Change the translation mode to m.
    void setMode(Mode m)
    { mode_ = m; tlb_.setMode(m); }

    // Change the translation mode of VS (V==1) to m.
    void setVsMode(Mode m)
    { vsMode_ = m; vsTlb_.setMode(m); }

    // Change the translation mode to m for the 2nd stage of 2-stage
    // (VS) translation.
    void setStage2Mode(Mode m)
    { stage2Mode_ = m; stage2Tlb_.setMode(m); }

    /// Set the address space id (asid).
    void setAsid(uint32_t asid)
    { asid_ = asid; }

    /// Set the address space id (asid) for VS mode.
    void setVsAsid(uint32_t asid)
    { vsAsid_ = asid; }

    /// Set the virtual machine id for 2-stage translation.
    void setVmid(uint32_t vmid)
    { vmid_ = vmid; }

    /// Set the trusted world id (wid). This is for the static trusted execution
    /// environment (STEE).
    void setWorldId(uint32_t wid)
    { wid_ = wid; }

    /// Make executable pages also readable (supports MXR bit in
    /// MSTATUS/SSTATUS).  This affects both stages of translation in
    /// virtual mode.
    void setExecReadable(bool flag)
    { execReadable_ = flag; }

    /// Make executable pages also readable (supports MXR bit in VSSTATUS).
    /// This only affects stage1 translation.
    void setStage1ExecReadable(bool flag)
    { s1ExecReadable_ = flag; }

    /// Return the stage1 executable-readable state (MXR bit in VSSTATUS).
    bool stage1ExecReadable() const
    { return s1ExecReadable_; }

    /// Return the executable-readable state (MXR bit is MSTATUS).
    bool execReadable() const
    { return execReadable_; }

    /// Allow supervisor-mode code to access user-mode pages (supports SUM
    /// bit in MSTATUS).
    void setSum(bool flag)
    { sum_ = flag; }

    /// Return the SUM bit last set by setSum.
    bool getSum() const
    { return sum_; }

    /// Allow supervisor-mode code to access user-mode pages (supports SUM
    /// bit in VSTATUS).
    void setVsSum(bool flag)
    { vsSum_ = flag; }

    /// Return the Vs SUM bit (as set by setVsSum).
    bool vsSum() const
    { return vsSum_; }

    /// Enable/disable shadow stack pages.
    void enableSs(bool flag)
    { ssEnabled_ = flag; }

    /// Enable/disable shadow stack pages.
    void enableVsSs(bool flag)
    { vsSsEnabled_ = flag; }

    /// Return true if the current access to a shadow stack page (SS enabled)
    /// is an access fault: a store by a non-shadow-stack instruction, or any
    /// cache-block operation. Loads and shadow-stack instructions are allowed.
    bool isSsAccessFault(bool load) const
    { return not ssMode_ and (cboMode_ or not load); }

    /// Determine if shadow stack page is protected. All loads
    /// are allowed to access shadow stack pages.
    bool isSsProt(bool virt, bool load) const
    {
      // Non-SS stores to SS pages always fault
      if (not ssMode_ and not load)
        return true;
      
      // For loads (SS or non-SS) and SS stores: only allowed if SS is enabled
      // When SS disabled, xwr=010b is reserved (spec line 1128-1129)
      return virt? not vsSsEnabled_ : not ssEnabled_;
    }

    /// Return true if successful and false if page size is not supported.
    bool setPageSize(uint64_t size);

    /// Return current address translation mode (SV32, SV39 ...)
    Mode mode() const
    { return mode_; }

    Mode vsMode() const
    { return vsMode_; }

    Mode stage2Mode() const
    { return stage2Mode_; }

    /// Return current address space id.
    uint32_t asid() const
    { return asid_; }

    /// Return current address space id for VS mode.
    uint32_t vsAsid() const
    { return vsAsid_; }

    /// Return current virtual machine id.
    uint32_t vmid() const
    { return vmid_; }

    /// Return the current trusted world id.
    uint32_t worldId() const
    { return wid_; }

    /// Return whether previous translation was page crossing.
    bool pageCross(bool flag) const
    { return (flag)? fetchPageCross_ : dataPageCross_; }

    /// Clear saved data for updated leaf level PTE.
    void clearUpdatedPtes()
    { updatedPtes_.clear(); }

    /// Remember value of page table entry modified by most recent translation.
    /// This is for reporting initial memory state.
    void saveUpdatedPte(uint64_t addr, unsigned size, uint64_t value)
    {
      if (trace_)
	updatedPtes_.emplace(updatedPtes_.end(), addr, size, value);
    }

    /// Set byte to the previous PTE value if address is within
    /// the PTE entry updated by the last translation. Leave
    /// byte unchanged otherwise.
    void getPrevByte(uint64_t addr, uint8_t& byte)
    {
      for (auto& prev : updatedPtes_)
	if (addr >= prev.addr_ and addr < prev.addr_ + prev.size_)
	  byte = (prev.value_ >> ((addr - prev.addr_)*8)) & 0xff;
    }

    /// Check for NAPOT on PTE and apply NAPOT fix-up if applicable. Returns false if PTE
    /// would cause a page-fault due to NAPOT, and true otherwise.
    template <typename PTE, typename VA>
    bool napotCheck(PTE& pte, VA va, int level)
    {
      if (not pte.hasNapot())
        return true;

      if (not napotEnabled_)
        return false;  // pte.N is reserved without Svnapot

      if (level >= 1)
        return false;  // pte.N == 1 reserved for level >= 1

      if ((pte.ppn(level) & 0xf) != 0x8)
        return false;  // Least sig 4 bits of ppn(level) must be 0x8

      pte.setPpn0((pte.ppn0() & ~0xf) | (va.vpn0() & 0xf));
      return true;
    }

    /// Return true if a walk of this hart, since the last translation fence, read a
    /// PTE other than the one at pteAddr in the same 64 KiB NAPOT range, with the
    /// same PPN and attributes as pte, A set and, if needDirty, D set.
    template <typename PTE>
    bool napotAliasHasAd(uint64_t pteAddr, const PTE& pte, bool needDirty) const
    {
      constexpr uint64_t count = 16;  // Only napot_bits == 4 (64 KiB) is defined.
      const uint64_t pteSize = PTE::size();
      uint64_t base = pteAddr & ~(count*pteSize - 1);
      for (uint64_t i = 0; i < count; ++i)
        {
          uint64_t addr = base + i*pteSize;
          if (addr == pteAddr)
            continue;
          auto iter = napotSeen_.find(addr);
          if (iter == napotSeen_.end())
            continue;
          PTE alias(0);
          alias.data_ = iter->second;
          if (alias.read() != pte.read() or alias.write() != pte.write() or
              alias.exec() != pte.exec() or alias.user() != pte.user() or
              alias.pbmt() != pte.pbmt() or (alias.ppn() | 0xf) != (pte.ppn() | 0xf))
            continue;
          if (alias.accessed() and (not needDirty or alias.dirty()))
            return true;
        }
      return false;
    }

    /// Remember the value of a NAPOT leaf PTE read (and possibly updated) by a walk.
    void recordNapotPte(uint64_t pteAddr, uint64_t value)
    {
      if (napotAdFromAlias_)
        napotSeen_[pteAddr] = value;
    }

    /// Forget the NAPOT leaf PTEs read since the last translation fence.
    void clearNapotSeen()
    { napotSeen_.clear(); }

    /// Svnapot allows a hart to use a translation cached from any PTE of a NAPOT
    /// range it has read, so an access may complete without setting A/D in the PTE
    /// selected by the address. If flag is true, the walk does not set A/D in a NAPOT
    /// leaf PTE, nor does it take a page fault on a PTE with A/D clear when A/D are not
    /// hardware updated (Svade), if this hart read another PTE of the range with the
    /// same PPN and permissions and A/D set since the last translation fence; an A/D
    /// update made by the implementation must then be supplied externally (e.g. by a
    /// memory poke).
    void setNapotAdFromAlias(bool flag)
    {
      napotAdFromAlias_ = flag;
      napotSeen_.clear();
    }

    /// Enable speculatively marking G-stage page tables dirty for non-leaf
    /// PTEs.
    void enableDirtyGForVsNonleaf(bool flag)
    { dirtyGForVsNonleaf_ = flag; }

    /// In trace mode, record the cause of the exception in the walk data.  Return the
    /// exception cause.
    /// Return the access fault for a failed implicit access of a page table walk (PTE read
    /// or A/D update) and remember that the fault is not on the explicit access.
    ExceptionCause implicitAccessFault(bool read, bool /*write*/, bool exec)
    {
      implAccFault_ = true;
      if (exec)  return ExceptionCause::INST_ACC_FAULT;
      if (read)  return ExceptionCause::LOAD_ACC_FAULT;
      return ExceptionCause::STORE_ACC_FAULT;
    }

    ExceptionCause traceException(ExceptionCause cause, bool exec, size_t walkIx)
    {
      if (trace_)
        {
          auto& walkVec = exec ? fetchWalks_ : dataWalks_;
          walkVec.at(walkIx).cause_ = cause;
        }
      return cause;
    }

  private:

    struct UpdatedPte
    {
      UpdatedPte(uint64_t addr, unsigned size, uint64_t value)
	: addr_(addr), size_(size), value_(value)
      { }

      uint64_t addr_ = 0;
      unsigned size_ = 0;
      uint64_t value_ = 0;
    };

    // Memory& memory_;
    uint64_t rootPage_ = 0;         // Root page for S mode (V==0).
    uint64_t vsRootPage_ = 0;       // Root page of VS 1st stage translation (V == 1).
    uint64_t rootPageStage2_ = 0;   // Root page of VS 2nd stage translation (V == 1).
    Mode mode_ = Mode::Bare;
    Mode vsMode_ = Mode::Bare;
    Mode stage2Mode_ = Mode::Bare;  // For 2nd stage translation.
    uint32_t asid_ = 0;             // Current address space identifier.
    uint32_t vsAsid_ = 0;           // Current virtual address space id.
    uint32_t vmid_ = 0;             // Current virtual machine id.
    uint32_t wid_ = 0;              // Current world id (for STEE).
    unsigned pageSize_ = 4096;
    unsigned pageBits_ = 12;
    uint64_t pageMask_ = 0xfff;
    unsigned hartIx_ = 0;

    uint64_t time_ = 0;  //  Access order

    bool trace_ = true;
    bool bigEndStage1_ = false;          // First-stage / single-stage implicit-access endianness.
    bool bigEndStage2_ = false;    // Second-stage (G-stage) implicit-access endianness.
    bool pbmtEnabled_ = false;
    bool vsPbmtEnabled_ = false;
    bool napotEnabled_ = false;
    bool rsw60t59bEnabled_ = false;
    bool ssEnabled_ = false;
    bool vsSsEnabled_ = false;

    std::vector<UpdatedPte> updatedPtes_;

    // Cached mstatus bits
    bool execReadable_ = false;  // MXR bit
    bool s1ExecReadable_ = false;  // MXR bit of vsstatus
    bool sum_ = false;  // Supervisor privilege can access user pages.
    bool vsSum_ = false;  // Supervisor privilege can access user pages for VS mode.
    bool faultOnFirstAccess_ = true;
    bool faultOnFirstAccess1_ = true;    // For stage1
    bool faultOnFirstAccess2_ = true;    // For stage2
    bool accessDirtyCheck_ = true;  // To be able to suppress AD check
    bool dirtyGForVsNonleaf_ = false;
    bool napotAdFromAlias_ = false;
    std::unordered_map<uint64_t, uint64_t> napotSeen_;  // NAPOT leaf PTE addr -> value read.

    bool xForR_ = false;   // True for hlvx.hu and hlvx.wu instructions: use exec for read
    bool ssMode_ = false;  // True if shadow stack instruction.
    bool cboMode_ = false;  // True if cache-block operation (CBO.*) instruction.

    std::vector<bool> supportedModes_; // Indexed by Mode.

    // Addresses of PTEs used in most recent instruction an data translations.
    bool forFetch_ = false;
    mutable std::vector<Walk> fetchWalks_;   // Instruction fetch walks of last instruction.
    mutable std::vector<Walk> dataWalks_;    // Data access walks of last instruction.

    std::array<PteCacheEntry, pteCacheSize_> pteCache_{};  // Coherent PTE cache.
    bool pteCacheActive_ = true;   // Off for multi-hart (see setPteCacheActive).
    mutable std::vector<Walk> walkPool_;     // Recycled Walk storage (retains inner capacity).
    const Walk emptyWalk_;

    // Track page crossing information
    bool fetchPageCross_ = false;
    bool dataPageCross_ = false;

    // Extra trap information
    bool s1ImplAccTrap_ = false;
    bool implAccFault_ = false;  // Access fault on a page table walk implicit access.
    bool s1ADUpdate_ = false;
    uint64_t s1Gpa_ = 0;         // Output of stage1 (guest physical address).

    Pbmt pbmt_ = Pbmt::None;
    Pbmt vsPbmt_ = Pbmt::None;

    bool twoStage_ = false;  // True if last translation was 2-stage.

    // PmpManager& pmpMgr_;
    Tlb tlb_;
    Tlb vsTlb_;
    Tlb stage2Tlb_;
  };

}
