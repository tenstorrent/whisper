#include <cmath>
#include <iostream>
#include <ios>
#include "VirtMem.hpp"

using namespace WdRiscv;


VirtMem::VirtMem(unsigned hartIx, unsigned pageSize, unsigned tlbSize)
  : pageSize_(pageSize), pageBits_(static_cast<unsigned>(std::log2(pageSize_))), hartIx_(hartIx), tlb_(tlbSize), vsTlb_(tlbSize), stage2Tlb_(tlbSize)
{
  supportedModes_.resize(unsigned(Mode::Limit_));
  setSupportedModes({Mode::Bare, Mode::Sv32, Mode::Sv39, Mode::Sv48, Mode::Sv57, Mode::Sv64});

  
  unsigned p2PageSize =  unsigned(1) << pageBits_;
  (void)p2PageSize;
  assert(p2PageSize == pageSize);
  assert(pageSize >= 64);

  tlb_.setMode(mode_);
  vsTlb_.setMode(vsMode_);
  stage2Tlb_.setMode(stage2Mode_);

  pageMask_ = pageSize_ - 1;
}


/// Page fault type for read/write/exec access (one and only one of
/// which must be true). This is for stage 1 or single-stage translation.
static constexpr
ExceptionCause
stage1PageFaultType(bool read, bool write, bool exec)
{
  if (exec)  return ExceptionCause::INST_PAGE_FAULT;
  if (read)  return ExceptionCause::LOAD_PAGE_FAULT;
  if (write) return ExceptionCause::STORE_PAGE_FAULT;
  assert(0 && "Error: Assertion failed");
  return ExceptionCause::STORE_PAGE_FAULT;
}


/// Page fault type for read/write/exec access (one and only one of
/// which must be true). This is for stage 2 translation only.
static constexpr
ExceptionCause
stage2PageFaultType(bool read, bool write, bool exec)
{
  if (exec)  return ExceptionCause::INST_GUEST_PAGE_FAULT;
  if (read)  return ExceptionCause::LOAD_GUEST_PAGE_FAULT;
  if (write) return ExceptionCause::STORE_GUEST_PAGE_FAULT;
  assert(0 && "Error: Assertion failed");
  return ExceptionCause::STORE_GUEST_PAGE_FAULT;
}


static constexpr
ExceptionCause
accessFaultType(bool read, bool write, bool exec)
{
  if (exec)  return ExceptionCause::INST_ACC_FAULT;
  if (read)  return ExceptionCause::LOAD_ACC_FAULT;
  if (write) return ExceptionCause::STORE_ACC_FAULT;
  assert(0 && "Error: Assertion failed");
  return ExceptionCause::LOAD_ACC_FAULT;
}


/// Change the exception resulting from an implicit access during the
/// VS-stage to the exception type corresponding to the original
/// explicit access (determined by one of read/write/exec). We keep
/// the guest page fault but we may change its flavor. See section
/// 9.5.1. of the privileged spec.
static constexpr
ExceptionCause
stage2ExceptionToStage1(ExceptionCause ec2, bool read, bool write, bool exec)
{
  using EC = ExceptionCause;
  if (ec2 == EC::INST_GUEST_PAGE_FAULT or ec2 == EC::LOAD_GUEST_PAGE_FAULT or
      ec2 == EC::STORE_GUEST_PAGE_FAULT)
    return stage2PageFaultType(read, write, exec);
  if (ec2 == EC::INST_ACC_FAULT or ec2 == EC::LOAD_ACC_FAULT or ec2 == EC::STORE_ACC_FAULT)
    return accessFaultType(read, write, exec);
  return ec2;
}


/// Change the exception from a inst/load exception to a store exception.
/// This is necessary for shadow-stack instructions.
static
ExceptionCause
toStoreException(ExceptionCause ec)
{
  using EC = ExceptionCause;
  assert(ec != EC::INST_PAGE_FAULT and ec != EC::INST_GUEST_PAGE_FAULT and
         ec != EC::INST_ACC_FAULT);
  if (ec == EC::LOAD_PAGE_FAULT)
    return stage1PageFaultType(false, true, false);
  if (ec == EC::LOAD_GUEST_PAGE_FAULT)
    return stage2PageFaultType(false, true, false);
  if (ec == EC::LOAD_ACC_FAULT)
    return accessFaultType(false, true, false);
  return ec;
}
ExceptionCause
VirtMem::translateForFetch2(uint64_t va, unsigned size, PrivilegeMode priv,
			    bool twoStage, uint64_t& gpa1, uint64_t& pa1,
                            uint64_t& gpa2, uint64_t& pa2)
{
  twoStage_ = twoStage;

  gpa1 = pa1 = gpa2 = pa2 = va;
  auto cause = translateForFetch(va, priv, twoStage, gpa1, pa1);
  if (cause != ExceptionCause::NONE)
    return cause;

  gpa2 = gpa1;
  pa2 = pa1;
  unsigned excess = va & (size - 1);  // va modulo size

  if (excess == 0)
    return ExceptionCause::NONE;

  // Misaligned acces. Check if crossing page boundary.
  uint64_t n1 = pageNumber(va);
  uint64_t n2 = pageNumber(va + size - 1);
  if (n1 == n2)
    return ExceptionCause::NONE;  // Not page crossing

  fetchPageCross_ = true;
  uint64_t va2 = n2*pageSize_;
  cause = translateForFetch(va2, priv, twoStage, gpa2, pa2);
  if (cause != ExceptionCause::NONE)
    {
      gpa1 = gpa2;
      pa1 = pa2 = va2;
    }

  return cause;
}


ExceptionCause
VirtMem::transAddrNoUpdate(uint64_t va, PrivilegeMode priv, bool twoStage,
			   bool read, bool write, bool exec, uint64_t& pa, bool useTlb)
{
  accessDirtyCheck_ = false;

  auto cause = transNoUpdate(va, priv, twoStage, read, write, exec, pa, useTlb);

  accessDirtyCheck_ = true;

  return cause;
}


ExceptionCause
VirtMem::transNoUpdate(uint64_t va, PrivilegeMode priv, bool twoStage,
		       bool read, bool write, bool exec, uint64_t& pa, bool useTlb)
{
  twoStage_ = twoStage;

  // Exactly one of read/write/exec must be true.
  assert((static_cast<int>(read) + static_cast<int>(write) + static_cast<int>(exec)) == 1);

  // TBD FIX -- use TLB for two-stage case.
  if (not twoStage)
    {
      if (mode_ == Mode::Bare)
	{
	  pa = va;
	  return ExceptionCause::NONE;
	}

      // Lookup virtual page number in TLB.
      uint64_t virPageNum = va >> pageBits_;
      TlbEntry* entry = useTlb? tlb_.findEntry(virPageNum, asid_, wid_) : nullptr;
      if (entry)
	{
          bool isSs = isSsPage(entry->read_, entry->write_, entry->exec_) and ssEnabled_;
	  // Use TLB entry.
	  if (priv == PrivilegeMode::User and not entry->user_)
	    return stage1PageFaultType(read, write, exec);
	  if (priv == PrivilegeMode::Supervisor)
	    if (entry->user_ and (exec or not sum_))
	      return stage1PageFaultType(read, write, exec);
	  bool ra = entry->read_ or (execReadable_ and entry->exec_) or isSs;
	  bool wa = entry->write_, xa = entry->exec_;
	  if ((read and not ra) or (write and not wa) or (exec and not xa))
            {
              // Zicfiss: instruction fetch from SS pages faults as access-fault.
              if (exec and not xa and isSs)
                return accessFaultType(read, write, exec);
	      return stage1PageFaultType(read, write, exec);
            }
	  // We do not check/update access/dirty bits.
	  pa = (entry->physPageNum_ << pageBits_) | (va & pageMask_);
          pbmt_ = Pbmt(entry->pbmt_);
	  return ExceptionCause::NONE;
	}
    }

  TlbEntry tlbEntry;
  return translateNoTlb(va, priv, twoStage, read, write, exec, pa, tlbEntry);
}


ExceptionCause
VirtMem::translateForLdSt2(uint64_t va, unsigned size, PrivilegeMode priv,
                           bool twoStage, bool load, uint64_t& gpa1, uint64_t& pa1,
                           uint64_t& gpa2, uint64_t& pa2)
{
  twoStage_ = twoStage;

  gpa1 = pa1 = gpa2 = pa2 = va;

  bool read = load, write = not load, exec = false;
  auto cause = translate(va, priv, twoStage, read, write, exec, gpa1, pa1);
  if (cause != ExceptionCause::NONE)
    return cause;

  gpa2 = gpa1;
  pa2 = pa1;
  unsigned excess = va & (size - 1);  // va modulo size

  if (excess == 0)
    return ExceptionCause::NONE;

  // Misaligned acces. Check if crossing page boundary.
  uint64_t n1 = pageNumber(va);
  uint64_t n2 = pageNumber(va + size - 1);
  if (n1 == n2)
    return ExceptionCause::NONE;  // Not page crossing

  uint64_t va2 = n2*pageSize_;
  cause = translate(va2, priv, twoStage, read, write, exec, gpa2, pa2);
  if (cause != ExceptionCause::NONE) {
    gpa1 = gpa2;
    pa1 = pa2 = va2;
  }

  return cause;
}


ExceptionCause
VirtMem::translateForSs(uint64_t va, PrivilegeMode priv,
                         bool twoStage, bool load, uint64_t& gpa1, uint64_t& pa1)
{
  ssMode_ = true;
  bool read = load, write = not load, exec = false;
  auto cause = translate(va, priv, twoStage, read, write, exec, gpa1, pa1);
  if (cause != ExceptionCause::NONE)
    cause = toStoreException(cause);
  ssMode_ = false;
  return cause;
}


ExceptionCause
VirtMem::translateForCbo(uint64_t va, PrivilegeMode priv,
                         bool twoStage, bool zero, uint64_t& gpa1, uint64_t& pa1)
{
  cboMode_ = true;
  bool read = not zero, write = zero, exec = false;
  auto cause = translate(va, priv, twoStage, read, write, exec, gpa1, pa1);
  if (cause != ExceptionCause::NONE)
    cause = toStoreException(cause);
  cboMode_ = false;
  return cause;
}


ExceptionCause
VirtMem::translate(uint64_t va, PrivilegeMode priv, bool twoStage,
		   bool read, bool write, bool exec, uint64_t& gpa, uint64_t& pa)
{
  twoStage_ = twoStage;
  implAccFault_ = false;

  if (twoStage)
    return twoStageTranslate(va, priv, read, write, exec, gpa, pa);

  // Exactly one of read/write/exec must be true.
  assert((static_cast<int>(read) + static_cast<int>(write) + static_cast<int>(exec)) == 1);

  pa = va;

  // Shadow-stack instructions raise an access fault when in Bare mode.
  if (mode_ == Mode::Bare)
    return ssMode_? accessFaultType(read, write, exec) : ExceptionCause::NONE;

  // Lookup virtual page number in TLB.
  uint64_t virPageNum = va >> pageBits_;
  TlbEntry* entry = tlb_.findEntryUpdateTime(virPageNum, asid_, wid_);
  if (entry)
    {
      bool isSs = isSsPage(entry->read_, entry->write_, entry->exec_) and ssEnabled_;
      // Zicfiss: xwr=010 is reserved when SS pages are disabled. Changes to
      // xSSE take effect without an sfence, so the entry may be stale.
      if (isSsPage(entry->read_, entry->write_, entry->exec_) and not ssEnabled_)
        return stage1PageFaultType(read, write, exec);
      // Use TLB entry.
      if (priv == PrivilegeMode::User and not entry->user_)
        return stage1PageFaultType(read, write, exec);
      if (priv == PrivilegeMode::Supervisor)
	if (entry->user_ and (exec or not sum_))
	  return stage1PageFaultType(read, write, exec);
      // Zicfiss: a non-SS store or a CBO to an SS page is an access fault.
      if (isSs and not exec and isSsAccessFault(read))
        return accessFaultType(read, write, exec);

      if (ssMode_)
        {
          if (entry->read_ and not entry->write_ and not entry->exec_)
            return stage1PageFaultType(read, write, exec);
          if (not isSs)
            return accessFaultType(read, write, exec);
        }

      bool ra = entry->read_ or (execReadable_ and entry->exec_) or isSs;
      bool wa = entry->write_, xa = entry->exec_;
      if ((read and not ra) or (write and not wa) or (exec and not xa))
        {
          // Zicfiss: instruction fetch from SS pages faults as access-fault.
          if (exec and not xa and isSs)
            return accessFaultType(read, write, exec);
          return stage1PageFaultType(read, write, exec);
        }
      if (not entry->accessed_ or (write and not entry->dirty_))
	entry->valid_ = false;
      if (entry->valid_)
	{
	  pa = (entry->physPageNum_ << pageBits_) | (va & pageMask_);
	  pbmt_ = Pbmt(entry->pbmt_);
	  return ExceptionCause::NONE;
	}
    }

  TlbEntry tlbEntry;
  auto cause = translateNoTlb(va, priv, twoStage, read, write, exec, pa, tlbEntry);

  // If successful, put translation results in TLB.
  if (cause == ExceptionCause::NONE)
    tlb_.insertEntry(tlbEntry);

  return cause;
}


ExceptionCause
VirtMem::twoStageTranslateNoTlb(uint64_t va, PrivilegeMode priv, bool read,
				bool write, bool exec, uint64_t& pa, TlbEntry& entry)
{
  (void) priv;  // TODO: remove priv
  uint64_t gpa = va;
  if (vsMode_ != Mode::Bare)
    {
      auto cause = stage1TranslateNoTlb(va, priv, read, write, exec, gpa, entry);
      if (cause != ExceptionCause::NONE)
	return cause;
    }

  if (stage2Mode_ == Mode::Bare)
    {
      pbmt_ = Pbmt::None;   // PMAs are the intermediate attributes.
      pa = gpa;
      return ExceptionCause::NONE;
    }

  TlbEntry entry2;
  return stage2TranslateNoTlb(gpa, read, write, exec, /* isPteAddr */ false, pa, entry2);
}


ExceptionCause
VirtMem::translateNoTlb(uint64_t va, PrivilegeMode priv, bool twoStage, bool read,
			bool write, bool exec, uint64_t& pa, TlbEntry& entry)
{
  twoStage_ = twoStage;

  if (twoStage)
    return twoStageTranslateNoTlb(va, priv, read, write, exec, pa, entry);

  // Perform a page table walk.
  if (mode_ == Mode::Sv32)
    return pageTableWalk<Pte32, Va32>(va, priv, read, write, exec, pa, entry);

  ExceptionCause (VirtMem::*walkFn)(uint64_t, PrivilegeMode, bool, bool, bool, uint64_t&, TlbEntry&);
  unsigned vaMsb = 0;  // Most significant bit of va

  if (mode_ == Mode::Sv39)
    {
      vaMsb = 38; // Bits 63 to 39 of va must equal bit 38
      walkFn = &VirtMem::pageTableWalk<Pte39, Va39>;
    }
  else if (mode_ == Mode::Sv48)
    {
      vaMsb = 47; // Bits 63 to 48 of va must equal bit 47
      walkFn = &VirtMem::pageTableWalk<Pte48, Va48>;
    }
  else if (mode_ == Mode::Sv57)
    {
      vaMsb = 56; // Bits 63 to 57 of va must equal bit 56
      walkFn = &VirtMem::pageTableWalk<Pte57, Va57>;
    }
  else
    {
      assert(0 and "Unsupported virtual memory mode.");
      return ExceptionCause::LOAD_PAGE_FAULT;
    }

  // Bits higher than bit vaMsb must be identical to bit vaMsb.
  uint64_t va1 = va;
  uint64_t va2 = (int64_t(va) << (63-vaMsb)) >> (63-vaMsb); // Expected va.
  if (va1 != va2)
    return stage1PageFaultType(read, write, exec);

  return (this->*walkFn)(va, priv, read, write, exec, pa, entry);
}


ExceptionCause
VirtMem::stage2TranslateNoTlb(uint64_t va, bool read, bool write, bool exec,
                              bool isPteAddr, uint64_t& pa, TlbEntry& entry)
{
  s1Gpa_ = va;

  if (stage2Mode_ == Mode::Bare)
    {
      pbmt_ = Pbmt::None;   // PMAs are the intermediate attributes.
      pa = va;
      return ExceptionCause::NONE;
    }

  // Perform a page table walk.
  ExceptionCause (VirtMem::*stage2PageTableWalk)(uint64_t, bool, bool, bool, bool, uint64_t&, TlbEntry&);
  unsigned lowerMaskBitIndex = 0;

  if (stage2Mode_ == Mode::Sv32)
    {
      // Part 2 of address translation: Bits 63-34 must be zero
      lowerMaskBitIndex   = 34;
      stage2PageTableWalk = &VirtMem::stage2PageTableWalk<Pte32, Va32x4>;
    }
  else if (stage2Mode_ == Mode::Sv39)
    {
      // Part 2 of address translation: Bits 63-41 must be zero
      lowerMaskBitIndex   = 41;
      stage2PageTableWalk = &VirtMem::stage2PageTableWalk<Pte39, Va39x4>;
    }
  else if (stage2Mode_ == Mode::Sv48)
    {
      // Part 2 of address translation: Bits 63-50 must be zero
      lowerMaskBitIndex   = 50;
      stage2PageTableWalk = &VirtMem::stage2PageTableWalk<Pte48, Va48x4>;
    }
  else if (stage2Mode_ == Mode::Sv57)
    {
      // Part 2 of address translation: Bits 63-59 must be zero
      lowerMaskBitIndex   = 59;
      stage2PageTableWalk = &VirtMem::stage2PageTableWalk<Pte57, Va57x4>;
    }
  else
    {
      assert(0 and "Unsupported virtual memory mode.");
      return ExceptionCause::LOAD_PAGE_FAULT;
    }

  if ((va >> lowerMaskBitIndex) != 0)
    return stage2PageFaultType(read, write, exec);
  return (this->*stage2PageTableWalk)(va, read, write, exec, isPteAddr, pa, entry);
}


ExceptionCause
VirtMem::stage2Translate(uint64_t va, PrivilegeMode priv, bool read, bool write,
			 bool exec, bool isPteAddr, uint64_t& pa, TlbEntry* leafEntry)
{
  (void) priv;  // FIX: remove priv.
  s1ImplAccTrap_ = false;
  s1Gpa_ = va;

  // Exactly one of read/write/exec must be true.
  assert((static_cast<int>(read) + static_cast<int>(write) + static_cast<int>(exec)) == 1);

  if (stage2Mode_ == Mode::Bare)
    {
      // With hgatp Bare the PMAs are the intermediate attributes: clear any PBMT left over
      // from an earlier single-stage translation (e.g. the HS-mode fetch of an HLV).
      pbmt_ = Pbmt::None;
      pa = va;
      return ExceptionCause::NONE;
    }

  // Lookup virtual page number in TLB.
  uint64_t virPageNum = va >> pageBits_;
  TlbEntry* entry = stage2Tlb_.findEntryUpdateTime(virPageNum, vsAsid_, vmid_, wid_);
  if (entry)
    {
      // Use TLB entry.
      if (not entry->user_)
        return stage2PageFaultType(read, write, exec);
      bool ra = entry->read_ or (execReadable_ and entry->exec_ and not isPteAddr);
      if (not isPteAddr and xForR_)
	ra = entry->exec_;
      bool wa = entry->write_, xa = entry->exec_;
      // shadow stack G-stage page requires both read and write permissions
      if (not isPteAddr and ssMode_ and (not ra or not wa))
        return stage2PageFaultType(read, write, exec);
      if ((read and not ra) or (write and not wa) or (exec and not xa))
        return stage2PageFaultType(read, write, exec);
      if (not entry->accessed_ or (write and not entry->dirty_))
	entry->valid_ = false;
      if (entry->valid_)
	{
	  pa = (entry->physPageNum_ << pageBits_) | (va & pageMask_);
	  pbmt_ = Pbmt(entry->pbmt_);
	  if (leafEntry)
	    *leafEntry = *entry;
	  return ExceptionCause::NONE;
	}
    }

  TlbEntry tlbEntry;
  auto cause = stage2TranslateNoTlb(va, read, write, exec, isPteAddr, pa, tlbEntry);

  // If successful, put translation results in TLB.
  if (cause == ExceptionCause::NONE)
    {
      stage2Tlb_.insertEntry(tlbEntry);
      if (leafEntry)
	*leafEntry = tlbEntry;
    }

  return cause;
}


ExceptionCause
VirtMem::twoStageTranslate(uint64_t va, PrivilegeMode priv, bool read, bool write,
			   bool exec, uint64_t& gpa, uint64_t& pa)
{
  // Exactly one of read/write/exec must be true.
  assert((static_cast<int>(read) + static_cast<int>(write) + static_cast<int>(exec)) == 1);

  gpa = pa = va;
  // Shadow stack instruction raises access fault when in BARE mode.
  if (vsMode_ == Mode::Bare and ssMode_)
    return accessFaultType(read, write, exec);

  if (vsMode_ != Mode::Bare)
    {
      auto cause = stage1Translate(va, priv, read, write, exec, gpa);
      if (cause != ExceptionCause::NONE)
        return cause;
    }

  return stage2Translate(gpa, priv, read, write, exec, /* isPteAddr */ false, pa);
}


ExceptionCause
VirtMem::stage1Translate(uint64_t va, PrivilegeMode priv, bool read, bool write,
                         bool exec, uint64_t& gpa, TlbEntry* leafEntry)
{
  s1ImplAccTrap_ = false;

  // Lookup virtual page number in TLB.
  uint64_t virPageNum = va >> pageBits_;
  TlbEntry* entry = vsTlb_.findEntryUpdateTime(virPageNum, vsAsid_, vmid_, wid_);
  if (entry)
    {
      bool isSs = isSsPage(entry->read_, entry->write_, entry->exec_) and vsSsEnabled_;
      // Zicfiss: xwr=010 is reserved when SS pages are disabled. Changes to
      // xSSE take effect without an sfence, so the entry may be stale.
      if (isSsPage(entry->read_, entry->write_, entry->exec_) and not vsSsEnabled_)
        return stage1PageFaultType(read, write, exec);
      if (priv == PrivilegeMode::User and not entry->user_)
        return stage1PageFaultType(read, write, exec);
      if (priv == PrivilegeMode::Supervisor)
        if (entry->user_ and (exec or not vsSum_))
          return stage1PageFaultType(read, write, exec);
      // Zicfiss: a non-SS store or a CBO to an SS page is an access fault.
      if (isSs and not exec and isSsAccessFault(read))
        return accessFaultType(read, write, exec);

      if (ssMode_)
        {
          if (entry->read_ and not entry->write_ and not entry->exec_)
            return stage1PageFaultType(read, write, exec);
          if (not isSs)
            return accessFaultType(read, write, exec);
        }

      bool ra = entry->read_ or ((execReadable_ or s1ExecReadable_) and entry->exec_) or isSs;
      if (xForR_)
        ra = entry->exec_;
      bool wa = entry->write_, xa = entry->exec_;
      if ((read and not ra) or (write and not wa) or (exec and not xa))
        {
          // Zicfiss: instruction fetch from SS pages faults as access-fault.
          if (exec and not xa and isSs)
            return accessFaultType(read, write, exec);
          return stage1PageFaultType(read, write, exec);
        }
      if (not entry->accessed_ or (write and not entry->dirty_))
        entry->valid_ = false;
      if (entry->valid_)
        {
          // Use TLB entry.
          vsPbmt_ = Pbmt(entry->pbmt_);
          gpa = (entry->physPageNum_ << pageBits_) | (va & pageMask_);
          if (leafEntry)
            *leafEntry = *entry;
        }
    }

  ExceptionCause cause = ExceptionCause::NONE;
  if (not entry or not entry->valid_)
    {
      TlbEntry tlbEntry;
      cause = stage1TranslateNoTlb(va, priv, read, write, exec, gpa, tlbEntry);

      // If successful, put stage1 translation results in TLB.
      if (cause == ExceptionCause::NONE)
        {
          vsTlb_.insertEntry(tlbEntry);
          if (leafEntry)
            *leafEntry = tlbEntry;
        }
    }

  return cause;
}


ExceptionCause
VirtMem::stage1TranslateNoTlb(uint64_t va, PrivilegeMode priv, bool read, bool write,
			      bool exec, uint64_t& pa, TlbEntry& entry)
{
  s1ImplAccTrap_ = false;

  if (vsMode_ == Mode::Bare)
    {
      pa = va;
      return ExceptionCause::NONE;
    }

  ExceptionCause (VirtMem::*walkFn)(uint64_t, PrivilegeMode, bool, bool, bool, uint64_t&, TlbEntry&);

  if (vsMode_ == Mode::Sv32)
    {
      auto cause =  stage1PageTableWalk<Pte32, Va32>(va, priv, read, write, exec, pa, entry);
      s1ImplAccTrap_ = cause != ExceptionCause::NONE;
      return cause;
    }

  unsigned vaMsb = 0;  // Most significant bit of va

  if (vsMode_ == Mode::Sv39)
    {
      vaMsb = 38; // Bits 63 to 39 of va must equal bit 38
      walkFn = &VirtMem::stage1PageTableWalk<Pte39, Va39>;
    }
  else if (vsMode_ == Mode::Sv48)
    {
      vaMsb = 47; // Bits 63 to 48 of va must equal bit 47
      walkFn = &VirtMem::stage1PageTableWalk<Pte48, Va48>;
    }
  else if (vsMode_ == Mode::Sv57)
    {
      vaMsb = 56; // Bits 63 to 57 of va must equal bit 56
      walkFn = &VirtMem::stage1PageTableWalk<Pte57, Va57>;
    }
  else
    {
      assert(0 and "Unsupported virtual memory mode.");
      return ExceptionCause::LOAD_PAGE_FAULT;
    }

  // Bits higher than bit vaMsb must be identical to bit vaMsb.
  uint64_t va1 = va;
  uint64_t va2 = (int64_t(va) << (63-vaMsb)) >> (63-vaMsb); // Expected va.
  if (va1 != va2)
    return stage1PageFaultType(read, write, exec);

  auto cause = (this->*walkFn)(va, priv, read, write, exec, pa, entry);
  s1ImplAccTrap_ = cause != ExceptionCause::NONE;
  return cause;
}


/// Compute the physical address given the virtual address, the leaf PTE, and the level of
/// that leaf pte.
template<typename VA, typename PTE>
uint64_t
computePhysAddr(const VA& va, const PTE& pte, int leafLevel)
{
  const auto levels = pte.levels();

  uint64_t pa = va.offset();

  for (int j = 0; j < leafLevel; ++j)
    pa = pa | (va.vpn(j) << pte.paPpnShift(j)); // Copy from va to pa

  for (unsigned j = leafLevel; j < levels; ++j)
    {
      uint64_t ppnVal = pte.ppn(j);
      unsigned napotBits = pte.napotBits(j);
      if (napotBits)
        {
          uint64_t mask = (uint64_t(1) << napotBits) - 1;
          ppnVal = (ppnVal & ~mask) | (va.vpn(j) & mask);
        }
      pa = pa | ppnVal << pte.paPpnShift(j);
    }

  return pa;
}


template<typename PTE, typename VA>
ExceptionCause
VirtMem::pageTableWalk(uint64_t address, PrivilegeMode privMode, bool read, bool write,
		       bool exec, uint64_t& pa, TlbEntry& tlbEntry)
{
  // 1. Root is "a" in section 11.3.2 of the privileged spec, ii is "i" in that section.
  uint64_t root = rootPage_ * pageSize_;

  PTE pte(0);
  const unsigned levels = pte.levels();
  const unsigned pteSize = pte.size();
  int ii = levels - 1;

  VA va(address);

  // Collect PTE addresses used in the translation process.
  auto& walkVec = exec ? fetchWalks_ : dataWalks_;
  auto walkIx = walkVec.size();
  if (trace_)
    addWalk(walkVec, address, pte.mode());

  bool global = false;
  bool aUpdated = false, dUpdated = false;  // For tracing: A/D written by traversal.
  pbmt_ = Pbmt::None;

  while (true)
    {
      // 2.
      uint64_t pteAddr = root + va.vpn(ii)*pteSize;

      if (trace_)
        {
          walkVec.back().addrs_.push_back(pteAddr);  // Save PTE addr.
          walkVec.back().ptes_.push_back(0);         // PTE value place holder.
        }

      // Read the PTE through the coherent PTE cache (skips the memory read and
      // the PMP/PMA access check on a hit). isAddrReadable+memRead would both
      // fault as accessFault, so the combined check is trace-equivalent.
      if (not readPteCached(pteAddr, pte.data_))
	return traceException(implicitAccessFault(read, write, exec), exec, walkIx);

      if (trace_)
        walkVec.back().ptes_.back() = pte.data_;  // Save PTE value.
      if (not napotCheck(pte, va, ii))
        return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);

      // 3.
      if (not isValidPte(pte))
        if (not (ssEnabled_ and isSsPte(pte)))
          return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);

      // 4.
      global = global or pte.global();
      if (not pte.read() and not pte.write() and not pte.exec())
        {  // pte is a pointer to the next level
	  if (pte.accessed() or pte.dirty() or pte.user() or pte.pbmt() != 0)
            return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);  // A/D/U bits must be zero in non-leaf entries.
          ii = ii - 1;
          if (ii < 0)
            return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);
          root = pte.ppn() * pageSize_;
          continue;  // goto 2.
        }

      // 5.  pte.read_ or pte.exec_ : leaf pte
      if (trace_)
        {
          walkVec.back().result_ = computePhysAddr(va, pte, ii);
          walkVec.back().complete_ = true;
        }

      if (pbmtEnabled_)
	{
          if (trace_)
            walkVec.back().pbmt_ = static_cast<Pbmt>(pte.pbmt());
	  if (pte.pbmt() == 3)
	    return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);  // pbmt=3 is reserved.
	}
      else if (pte.pbmt() != 0)
        return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);  // Reserved pbmt bits must be 0.

      if (privMode == PrivilegeMode::User and not pte.user())
        return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);
      if (privMode == PrivilegeMode::Supervisor and pte.user() and
	  (not sum_ or exec))
        return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);

      // 6.
      for (int j = 0; j < ii; ++j)
	if (pte.ppn(j) != 0)
          return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);

      // Zicfiss: a non-SS store or a CBO to an SS page is an access fault.
      if (isSsPte(pte) and ssEnabled_ and not exec and isSsAccessFault(read))
        return traceException(accessFaultType(read, write, exec), exec, walkIx);

      if (ssMode_)
        {
          // Read-only page raises page fault (see section 20.2.3 or privileged spec)
          if (pte.read() and not pte.write() and not pte.exec())
            return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);
          if (not isSsPte(pte))
            return traceException(accessFaultType(read, write, exec),  exec, walkIx);
        }

      bool pteRead = pte.read() or
                      (execReadable_ and pte.exec()) or
                      (isSsPte(pte) and ssEnabled_);
      if ((read and not pteRead) or (write and not pte.write()) or
	  (exec and not pte.exec()))
        {
          // Zicfiss: instruction fetch from SS pages faults as access-fault.
          bool isSs = isSsPte(pte) and ssEnabled_;
          if (exec and not pte.exec() and isSs)
            return traceException(accessFaultType(read, write, exec), exec, walkIx);
          return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);
        }

      // 7.
      if (accessDirtyCheck_ and (not pte.accessed() or (write and not pte.dirty())))
	{
	  // We have a choice:
	  // Svnapot: the access may be served by a translation cached from another PTE of
	  // the NAPOT range that has A/D set. This applies whether the implementation
	  // faults on first access (Svade) or updates A/D (Svadu).
	  if (napotAdFromAlias_ and pte.hasNapot() and
	      napotAliasHasAd<PTE>(pteAddr, pte, write))
	    break;

	  // A. Page fault
	  if (faultOnFirstAccess_)
	    return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);  // A

	  if (napotAdFromAlias_ and pte.hasNapot() and
	      napotAliasHasAd<PTE>(pteAddr, pte, write))
	    break;

	  // Or B
	  saveUpdatedPte(pteAddr, sizeof(pte.data_), pte.data_);  // For logging

	  // B1. Check PMP.
	  if (not isAddrWritable(pteAddr))
	    return traceException(implicitAccessFault(read, write, exec), exec, walkIx);

	  {
	    // B2. Compare pte to the same coherent view used for the walk's PTE
	    // read (readPteCached above). Using memRead here would re-read the live
	    // (e.g. MCM data-cache) value, which can differ from the cached PTE the
	    // walk committed to and make the comparison below fail forever (the
	    // "continue" loops back to step 2 re-reading the same cached value).
	    PTE pte2(0);
	    if (! readPteCached(pteAddr, pte2.data_))
              assert(0 && "Error: Assertion failed");

            // Preserve the original pte.ppn (no NAPOT fixup).
            PTE orig = pte2;
            if (not napotCheck(pte2, va, ii))
              return traceException(stage1PageFaultType(read, write, exec), exec, walkIx);

	    if (pte.data_ != pte2.data_)
	      continue;  // Comparison fails: go back to step 2.

            aUpdated = not pte.bits_.accessed_;
	    pte.bits_.accessed_ = orig.bits_.accessed_ = true;
	    if (write)
              {
                dUpdated = not pte.bits_.dirty_;
                pte.bits_.dirty_ = orig.bits_.dirty_ = 1;
              }

	    if (not memWrite(pteAddr, bigEndStage1_, orig.data_))
              {
                std::cerr << "PTE write failed even though PMP/PMA checks passed\n";
                assert(0);
              }
            invalidatePteCache(pteAddr, sizeof(orig.data_));  // A/D update changed this PTE.
            // We do this for backward compatibility. This should not be done.
            if (trace_)
              walkVec.back().ptes_.back() = orig.data_;  // Update PTE value.
	  }
	}
      if (pte.hasNapot())
        recordNapotPte(pteAddr, pte.data_);
      break;
    }

  // 8.
  pa = computePhysAddr(va, pte, ii); // We recompute pa in case we looped updating dirty bit.

  if (trace_)
    {
      walkVec.back().result_ = pa;
      walkVec.back().aUpdated_ = aUpdated;
      walkVec.back().dUpdated_ = dUpdated;
    }

  // Update tlb-entry with data found in page table entry.
  tlbEntry.virtPageNum_ = address >> pageBits_;
  tlbEntry.physPageNum_ = pa >> pageBits_;
  tlbEntry.asid_ = asid_;
  tlbEntry.wid_ = wid_;
  tlbEntry.valid_ = true;
  tlbEntry.global_ = global;
  tlbEntry.user_ = pte.user();
  tlbEntry.read_ = pte.read();
  tlbEntry.write_ = pte.write();
  tlbEntry.exec_ = pte.exec();
  tlbEntry.accessed_ = pte.accessed();
  tlbEntry.dirty_ = pte.dirty();
  tlbEntry.level_ = 1+ii;
  tlbEntry.pbmt_ = pte.pbmt();

  pbmt_ = Pbmt(pte.pbmt());

  return ExceptionCause::NONE;
}


template<typename PTE, typename VA>
ExceptionCause
VirtMem::stage2PageTableWalk(uint64_t address, bool read, bool write, bool exec,
                             bool isPteAddr, uint64_t& pa, TlbEntry& tlbEntry)
{
  // 1. Root is "a" in section 11.3.2 of the privileged spec, ii is "i" in that section.
  uint64_t root = rootPageStage2_ * pageSize_;

  PTE pte(0);
  const unsigned levels = pte.levels();
  const unsigned pteSize = pte.size();
  int ii = levels - 1;

  VA va(address);

  // Collect PTE addresses used in the translation process.
  auto& walkVec = forFetch_ ? fetchWalks_ : dataWalks_;
  auto walkIx = walkVec.size();
  if (trace_)
    addWalk(walkVec, address, pte.mode(), true /*twoStage*/, true /*stage2*/);

  bool global = false;
  bool aUpdated = false, dUpdated = false;  // For tracing: A/D written by traversal.
  pbmt_ = Pbmt::None;

  while (true)
    {
      // 2.
      uint64_t pteAddr = root + va.vpn(ii)*pteSize;

      if (trace_)
        {
          walkVec.back().addrs_.push_back(pteAddr);  // Save PTE addr.
          walkVec.back().ptes_.push_back(0);         // PTE value place holder.
        }

      // Check PMP. The privMode here is the effective one that already accounts for MPRV.
      if (not isAddrReadable(pteAddr))
	return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

      if (not memRead(pteAddr, bigEndStage2_, pte.data_))
        return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

      if (trace_)
        walkVec.back().ptes_.back() = pte.data_;  // Save PTE value.
      if (not napotCheck(pte, va, ii))
        return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);

      // 3. The G-stage has no shadow-stack pages.
      if (not isValidPte(pte))
        return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);

      // 4.
      global = global or pte.global();
      if (not pte.read() and not pte.write() and not pte.exec())
        {  // pte is a pointer to the next level
	  if (pte.accessed() or pte.dirty() or pte.user() or pte.pbmt() != 0)
            return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);  // A/D/U bits must be zero in non-leaf entries.
          ii = ii - 1;
          if (ii < 0)
            return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);
          root = pte.ppn() * pageSize_;
          continue;  // goto 2.
        }

      // 5.  pte.read_ or pte.exec_ : leaf pte
      if (trace_)
        {
          walkVec.back().result_ = computePhysAddr(va, pte, ii);
          walkVec.back().complete_ = true;
        }

      if (pbmtEnabled_)
	{
          if (trace_)
            walkVec.back().pbmt_ = static_cast<Pbmt>(pte.pbmt());
	  if (pte.pbmt() == 3)
	    return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);  // pbmt=3 is reserved.
	}
      else if (pte.pbmt() != 0)
        return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);  // Reserved pbmt bits must be 0.
      if (not pte.user())
        return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);  // All access as though in User mode.

      bool pteRead = pte.read() or (execReadable_ and pte.exec() and not isPteAddr);
      if (not isPteAddr and xForR_) // xForR_ (hlvx) has no effect when translating for a PTE addr
	pteRead = pte.exec();
      // shadow stack G-stage page requires both read and write permissions
      if (not isPteAddr and ssMode_)
        if (not pteRead or not pte.write())
          return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);
      if ((read and not pteRead) or (write and not pte.write()) or
	  (exec and not pte.exec()))
        return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);

      // 6.
      for (int j = 0; j < ii; ++j)
	if (pte.ppn(j) != 0)
          return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);

      bool failCheck = not pte.accessed() or (write and not pte.dirty());

      // The G-stage PTE of a VS-stage page-table page may get D set speculatively by an
      // implicit access (dirtyGForVsNonleaf_) only if it provides write permission
      // (privileged spec, Addressing and Memory Protection: "If the G-stage PTE provides
      // write permission, an update to the D bit ... that results from an implicit access
      // to a VS-stage PTE may be inexact"), and never when hardware A/D updates are off:
      // menvcfg.ADUE=0 means Svade for G-stage translation (faultOnFirstAccess2_).
      bool specDirty = dirtyGForVsNonleaf_ and isPteAddr and pte.write() and not faultOnFirstAccess2_;

      // 7.
      if (accessDirtyCheck_ and (failCheck or (specDirty and not pte.dirty())))
	{
	  // We have a choice:
	  // Svnapot: the access may be served by a translation cached from another PTE of
	  // the NAPOT range that has A/D set (see the single-stage walk).
	  if (napotAdFromAlias_ and pte.hasNapot() and
	      napotAliasHasAd<PTE>(pteAddr, pte, write or specDirty))
	    break;

	  // A. Page fault
	  if (faultOnFirstAccess2_ and failCheck)
	    return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);  // A

	  if (napotAdFromAlias_ and pte.hasNapot() and
	      napotAliasHasAd<PTE>(pteAddr, pte, write or (dirtyGForVsNonleaf_ and isPteAddr)))
	    break;

	  // Or B
	  saveUpdatedPte(pteAddr, sizeof(pte.data_), pte.data_);  // For logging

	  // B1. Check PMP.
	  if (not isAddrWritable(pteAddr))
	    return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

	  {
	    // B2. Compare pte to memory.
	    PTE pte2(0);
	    if (!memRead(pteAddr, bigEndStage2_, pte2.data_))
              assert(0 && "Error: Assertion failed");

            // Preserve the original pte.ppn (no NAPOT fixup).
            PTE orig = pte2;
            if (not napotCheck(pte2, va, ii))
              return traceException(stage2PageFaultType(read, write, exec), forFetch_, walkIx);

	    if (pte.data_ != pte2.data_)
	      continue;  // Comparison fails: go back to step 2.

            aUpdated = not pte.bits_.accessed_;
	    pte.bits_.accessed_ = orig.bits_.accessed_ = 1;
	    if (write or specDirty)
              {
                dUpdated = not pte.bits_.dirty_;
                pte.bits_.dirty_ = orig.bits_.dirty_ = 1;
              }

	    if (not memWrite(pteAddr, bigEndStage2_, orig.data_))
              {
                std::cerr << "PTE write failed even though PMP/PMA checks passed\n";
                assert(0);
              }

            // We do this for backward compatibility. This should not be done.
            if (trace_)
              walkVec.back().ptes_.back() = orig.data_;  // Update PTE value.
	  }
	}
      if (pte.hasNapot())
        recordNapotPte(pteAddr, pte.data_);
      break;
    }

  // 8.
  pa = computePhysAddr(va, pte, ii); // We recompute pa in case we looped updating dirty bit.

  if (trace_)
    {
      walkVec.back().result_ = pa;
      walkVec.back().aUpdated_ = aUpdated;
      walkVec.back().dUpdated_ = dUpdated;
    }

  // Update tlb-entry with data found in page table entry.
  tlbEntry.virtPageNum_ = address >> pageBits_;
  tlbEntry.physPageNum_ = pa >> pageBits_;
  tlbEntry.asid_ = vsAsid_;
  tlbEntry.vmid_ = vmid_;
  tlbEntry.wid_ = wid_;
  tlbEntry.valid_ = true;
  tlbEntry.global_ = false;    // G bit should be zero and must be ignored per spec.
  tlbEntry.user_ = pte.user();
  tlbEntry.read_ = pte.read();
  tlbEntry.write_ = pte.write();
  tlbEntry.exec_ = pte.exec();
  tlbEntry.accessed_ = pte.accessed();
  tlbEntry.dirty_ = pte.dirty();
  tlbEntry.level_ = 1+ii;
  tlbEntry.pbmt_ = pte.pbmt();

  pbmt_ = Pbmt(pte.pbmt());

  return ExceptionCause::NONE;
}


template<typename PTE, typename VA>
ExceptionCause
VirtMem::stage1PageTableWalk(uint64_t address, PrivilegeMode privMode, bool read, bool write,
			     bool exec, uint64_t& pa, TlbEntry& tlbEntry)
{
  s1ADUpdate_ = false;
  // 1. Root is "a" in section 11.3.2 of the privileged spec, ii is "i" in that section.
  uint64_t root = vsRootPage_ * pageSize_;

  PTE pte(0);
  const unsigned levels = pte.levels();
  const unsigned pteSize = pte.size();
  int ii = levels - 1;

  VA va(address);

  // Collect PTE addresses used in the translation process.
  auto& walkVec = forFetch_ ? fetchWalks_ : dataWalks_;
  auto walkIx = walkVec.size();  // For collection of trace info.
  // Stage2 translation may modify walkVec, we alawys use walkIx to find this walk.
  if (trace_)
    addWalk(walkVec, address, pte.mode(), true /*twoStage*/, false /*stage2*/);

  bool global = false;
  bool aUpdated = false, dUpdated = false;  // For tracing: A/D written by traversal.
  vsPbmt_ = Pbmt::None;

  while (true)
    {
      // 2.
      uint64_t gpteAddr = root + va.vpn(ii)*pteSize; // Guest PTE phys addr (a GPA).

      if (trace_)
        {
          walkVec.at(walkIx).addrs_.push_back(gpteAddr);  // Save PTE GPA.
          walkVec.at(walkIx).s1Spas_.push_back(0);        // Place holder PTE SPA.
          walkVec.at(walkIx).ptes_.push_back(0);          // PTE value place holder.
          walkVec.at(walkIx).s1Tail_ = false;    // Stage 1 tail PTE not valid.
        }

      // Translate guest pteAddr to host physical address.
      uint64_t pteAddr = gpteAddr; pa = gpteAddr;
      auto ec = stage2Translate(gpteAddr, privMode, true, false, false, /* isPteAddr */ true, pteAddr);
      if (ec != ExceptionCause::NONE)
	return traceException(stage2ExceptionToStage1(ec, read, write, exec), forFetch_, walkIx);

      if (trace_)
        walkVec.at(walkIx).s1Spas_.back() = pteAddr;  // Save PTE SPA.

      // Check PMP. The privMode here is the effective one that already accounts for MPRV.
      if (not isAddrReadable(pteAddr))
	return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

      if (not memRead(pteAddr, bigEndStage1_, pte.data_))
        return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

      if (trace_)
        {
          walkVec.at(walkIx).s1Tail_ = true;    // Stage 1 tail PTE valid.
          walkVec.at(walkIx).ptes_.back() = pte.data_;  // Save PTE value.
        }
      if (not napotCheck(pte, va, ii))
        return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);

      // 3.
      if (not isValidPte(pte))
        if (not (vsSsEnabled_ and isSsPte(pte)))
          return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);

      // 4.
      global = global or pte.global();
      if (not pte.read() and not pte.write() and not pte.exec())
        {  // pte is a pointer to the next level
	  if (pte.accessed() or pte.dirty() or pte.user() or pte.pbmt() != 0)
            return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);  // A/D/U bits must be 0 in non-leaf entries.
          ii = ii - 1;
          if (ii < 0)
            return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);
          root = pte.ppn() * pageSize_;
          continue;  // goto 2.
        }

      // 5.  pte.read_ or pte.exec_ : leaf pte
      if (trace_)
        {
          walkVec.at(walkIx).result_ = computePhysAddr(va, pte, ii);
          walkVec.at(walkIx).complete_ = true;
        }

      if (vsPbmtEnabled_)
	{
          if (trace_)
            walkVec.at(walkIx).pbmt_ = static_cast<Pbmt>(pte.pbmt());
	  if (pte.pbmt() == 3)
	    return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);  // pbmt=3 is reserved.
	}
      else if (pte.pbmt() != 0)
        return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);  // Reserved pbmt bits must be 0.
      if (privMode == PrivilegeMode::User and not pte.user())
        return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);
      if (privMode == PrivilegeMode::Supervisor and pte.user() and
	  (not vsSum_ or exec))
        return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);

      // 6.
      for (int j = 0; j < ii; ++j)
	if (pte.ppn(j) != 0)
          return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);

      // Zicfiss: a non-SS store or a CBO to an SS page is an access fault.
      if (isSsPte(pte) and vsSsEnabled_ and not exec and isSsAccessFault(read))
        return traceException(accessFaultType(read, write, exec), forFetch_, walkIx);

      if (ssMode_)
        {
          // Read-only page raises page fault (see section 20.2.3 or privileged spec)
          if (pte.read() and not pte.write() and not pte.exec())
            return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);
          if (not isSsPte(pte))
            return traceException(accessFaultType(read, write, exec), forFetch_, walkIx);
        }

      bool pteRead = pte.read() or
                      ((execReadable_ or s1ExecReadable_) and pte.exec()) or
                      (isSsPte(pte) and vsSsEnabled_);
      if (xForR_)
        pteRead = pte.exec();
      if ((read and not pteRead) or (write and not pte.write()) or
	  (exec and not pte.exec()))
        {
          // Zicfiss: instruction fetch from SS pages faults as access-fault.
          bool isSs = isSsPte(pte) and vsSsEnabled_;
          if (exec and not pte.exec() and isSs)
            return traceException(accessFaultType(read, write, exec), forFetch_, walkIx);
          return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);
        }

      // 7.
      if (accessDirtyCheck_ and (not pte.accessed() or (write and not pte.dirty())))
	{
	  // We have a choice:
	  // Svnapot: the access may be served by a translation cached from another PTE of
	  // the NAPOT range that has A/D set (see the single-stage walk).
	  if (napotAdFromAlias_ and pte.hasNapot() and
	      napotAliasHasAd<PTE>(pteAddr, pte, write))
	    break;

	  // A. Page fault
	  if (faultOnFirstAccess1_)
            return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);  // A

	  if (napotAdFromAlias_ and pte.hasNapot() and
	      napotAliasHasAd<PTE>(pteAddr, pte, write))
	    break;

	  // Or B
	  saveUpdatedPte(pteAddr, sizeof(pte.data_), pte.data_);  // For logging

          s1ADUpdate_ = true;

	  // B1. The PTE address is a guest physical address: the store must pass G-stage
	  // translation (write access) before PMP is checked on the resulting address.
	  uint64_t pteAddr2 = gpteAddr; pa = gpteAddr;
          bool trace = trace_; trace_ = false; // We don't trace this translation.
          ec = stage2Translate(gpteAddr, privMode, false, true, false, /* isPteAddr */ true, pteAddr2);
          trace_ = trace;
	  if (ec != ExceptionCause::NONE)
	    return traceException(stage2ExceptionToStage1(ec, read, write, exec), forFetch_, walkIx);
	  assert(pteAddr == pteAddr2);

	  // Check PMP.
	  if (not isAddrWritable(pteAddr))
	    return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

	  {
	    // B2. Compare pte to memory.
	    PTE pte2(0);
	    if (!memRead(pteAddr, bigEndStage1_, pte2.data_))
              assert(0 && "Error: Assertion failed");

            // Preserve the original pte.ppn (no NAPOT fixup).
            PTE orig = pte2;
            if (not napotCheck(pte2, va, ii))
              return traceException(stage1PageFaultType(read, write, exec), forFetch_, walkIx);

	    if (pte.data_ != pte2.data_)
	      continue;  // Comparison fails: go back to step 2.

            aUpdated = not pte.bits_.accessed_;
	    pte.bits_.accessed_ = orig.bits_.accessed_ = 1;
	    if (write)
              {
                dUpdated = not pte.bits_.dirty_;
                pte.bits_.dirty_ = orig.bits_.dirty_ = 1;
              }

	    if (not memWrite(pteAddr2, bigEndStage1_, orig.data_))
              return traceException(implicitAccessFault(read, write, exec), forFetch_, walkIx);

            // We do this for backward compatibility. This should not be done.
            if (trace_)
              walkVec.at(walkIx).ptes_.back() = orig.data_;  // Save PTE value.
	  }
	}
      if (pte.hasNapot())
        recordNapotPte(pteAddr, pte.data_);
      break;
    }

  // 8.
  pa = computePhysAddr(va, pte, ii); // We recompute pa in case we looped updating dirty bit.

  if (trace_)
    {
      walkVec.at(walkIx).result_ = pa;
      walkVec.at(walkIx).aUpdated_ = aUpdated;
      walkVec.at(walkIx).dUpdated_ = dUpdated;
    }

  // Update tlb-entry with data found in page table entry.
  tlbEntry.virtPageNum_ = address >> pageBits_;
  tlbEntry.physPageNum_ = pa >> pageBits_;
  tlbEntry.asid_ = vsAsid_;
  tlbEntry.vmid_ = vmid_;
  tlbEntry.wid_ = wid_;
  tlbEntry.valid_ = true;
  tlbEntry.global_ = global;
  tlbEntry.user_ = pte.user();
  tlbEntry.read_ = pte.read();
  tlbEntry.write_ = pte.write();
  tlbEntry.exec_ = pte.exec();
  tlbEntry.accessed_ = pte.accessed();
  tlbEntry.dirty_ = pte.dirty();
  tlbEntry.level_ = 1+ii;
  tlbEntry.pbmt_ = pte.pbmt();

  vsPbmt_ = Pbmt(pte.pbmt());

  return ExceptionCause::NONE;
}

bool
VirtMem::setPageSize(uint64_t size)
{
  if (size == 0)
    return false;

  auto bits = static_cast<unsigned>(std::log2(pageSize_));
  uint64_t p2Size =  uint64_t(1) << bits;

  if (size != p2Size)
    return false;
  
  pageBits_ = bits;
  pageSize_ = size;
  return true;
}


void
VirtMem::printPageTable(std::ostream& os) const
{
  std::ios_base::fmtflags flags(os.flags());

  os << "Page size: " << std::dec << pageSize_ << '\n';
  os << "Mode: ";
  switch(mode_)
    {
    case Mode::Bare: os << "Bare\n"; break;
    case Mode::Sv32: os << "Sv32\n"; break;
    case Mode::Sv39: os << "Sv39\n"; break;
    case Mode::Sv48: os << "Sv48\n"; break;
    case Mode::Sv57: os << "Sv57\n"; break;
    case Mode::Sv64: os << "Sv64\n"; break;
    default:   os << "???\n";  break;
    }

  os << "Root page number: 0x" << std::hex << rootPage_ << std::dec << '\n';
  uint64_t addr = rootPage_ * pageSize_;
  os << "Root page addr: 0x" << std::hex << addr << std::dec << '\n';

  std::string path = "/";

  if (mode_ == Mode::Bare)
    ;  // relax
  else if (mode_ == Mode::Sv32)
    printEntries<Pte32, Va32>(os, addr, path);
  else if (mode_ == Mode::Sv39)
    printEntries<Pte39, Va39>(os, addr, path);
  else if (mode_ == Mode::Sv48)
    printEntries<Pte48, Va48>(os, addr, path);
  else if (mode_ == Mode::Sv57)
    printEntries<Pte57, Va57>(os, addr, path);
  else
    os << "Unsupported virtual memory mode\n";
  os << "TLB:\n";
  tlb_.printTlb(os);
  os.flags(flags);
}


template<typename PTE, typename VA>
void
VirtMem::printEntries(std::ostream& os, uint64_t addr, const std::string& path) const
{
  os << "\n";
  os << "Page table page addr: 0x" << std::hex << addr << std::dec << '\n';
  os << "Path: " << path << '\n';

  unsigned entrySize = sizeof(PTE);
  unsigned entryCount = pageSize() / entrySize;

  uint64_t eaddr = addr;  // Entry address
  for (unsigned ix = 0; ix < entryCount; ++ix, eaddr += entrySize)
    {
      PTE pte(0);
      if (!memRead(eaddr, false /*bigEndian*/, pte.data_))
        pte.data_ = 0;

      if (not pte.valid())
        continue;

      bool leaf = pte.valid() and (pte.read() or pte.exec());
      os << "  ix:" << std::dec << ix << " addr:0x" << std::hex << eaddr
         << " data:0x" << std::hex << pte.data_ 
         << " rwx:" << pte.read() << pte.write() << pte.exec()
         << " leaf:" << leaf << " pa:0x" << (pte.ppn() * pageSize_) << std::dec << '\n';
    }

  eaddr = addr;
  for (unsigned ix = 0; ix < entryCount; ++ix, eaddr += entrySize)
    {
      PTE pte(0);
      if (!memRead(eaddr, false /*bigEndian*/, pte.data_))
        pte.data_ = 0;

      if (not pte.valid())
        continue;

      bool leaf = pte.valid() and (pte.read() or pte.exec());
      if (leaf)
        continue;

      std::string nextPath;
      if (path == "/")
        nextPath = path + std::to_string(ix);
      else
        nextPath = path + "/" + std::to_string(ix);

      uint64_t nextAddr = pte.ppn() * pageSize_;
      printEntries<PTE, VA>(os, nextAddr, nextPath);
    }
}
