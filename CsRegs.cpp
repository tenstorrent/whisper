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

#include <iostream>
#include <algorithm>
#include <cassert>
#include <cfenv>
#include <array>
#include <bit>
#include <tuple>
#include <random>
#include "CsRegs.hpp"
#include "FpRegs.hpp"
#include "VecRegs.hpp"
#include "float-util.hpp"
#include "util.hpp"
#include "PmaManager.hpp"
#include "Isa.hpp"

using namespace WdRiscv;


template <typename URV>
CsRegs<URV>::CsRegs(const PmpManager& pmpMgr, const PmaManager& pmaMgr)
  : pmpMgr_(pmpMgr), pmaMgr_(pmaMgr), regs_(size_t(CsrNumber::MAX_CSR_) + 1)
{
  // Define CSR entries.
  defineMachineRegs();
  defineSupervisorRegs();
  defineUserRegs();
  defineHypervisorRegs();
  defineDebugRegs();
  defineVectorRegs();
  defineFpRegs();
  defineAiaRegs();
  defineStateEnableRegs();
  defineEntropyReg();
  definePmaRegs();
  defineSteeRegs();
  defineSsRegs();
  defineAclicRegs();
  defineSmcntrpmfRegs();
}


template <typename URV>
CsRegs<URV>::~CsRegs()
{
  regs_.clear();
  nameToNumber_.clear();
}


template <typename URV>
Csr<URV>*
CsRegs<URV>::defineCsr(std::string name, CsrNumber csrn, bool mandatory,
		       bool implemented, URV resetValue, URV writeMask,
		       URV pokeMask, bool quiet)
{
  auto ix = size_t(csrn);

  if (ix >= regs_.size())
    return nullptr;

  if (nameToNumber_.contains(name))
    {
      if (not quiet)
	std::cerr << "Error: CSR " << name << " already defined\n";
      return nullptr;
    }

  auto& csr = regs_.at(ix);
  if (csr.isDefined())
    {
      if (not quiet)
	std::cerr << "Error: CSR 0x" << std::hex << size_t(csrn) << std::dec
		  << " is already defined as " << csr.getName() << '\n';
      return nullptr;
    }

  auto priv = PrivilegeMode((ix & 0x300) >> 8);
  if (priv == PrivilegeMode::Reserved) {
    priv = PrivilegeMode::Supervisor;
  }
  csr.definePrivilegeMode(priv);
  csr.setIsDebug(csrn >= CsrNumber::_MIN_DBG and csrn <= CsrNumber::_MAX_DBG);

  csr.setDefined(true);

  csr.config(name, csrn, mandatory, implemented, resetValue, writeMask, pokeMask);

  nameToNumber_.insert_or_assign(std::move(name), csrn);
  return &csr;
}


template <typename URV>
Csr<URV>*
CsRegs<URV>::findCsr(std::string_view name)
{
  const auto iter = nameToNumber_.find(name);
  if (iter == nameToNumber_.end())
    return nullptr;

  auto num = size_t(iter->second);
  if (num >= regs_.size())
    return nullptr;

  return &regs_.at(num);
}


template <typename URV>
Csr<URV>*
CsRegs<URV>::findCsr(CsrNumber number)
{
  auto ix = size_t(number);
  if (ix >= regs_.size())
    return nullptr;
  return &regs_.at(ix);
}


template <typename URV>
const Csr<URV>*
CsRegs<URV>::findCsr(CsrNumber number) const
{
  auto ix = size_t(number);
  if (ix >= regs_.size())
    return nullptr;
  return &regs_.at(ix);
}


template <typename URV>
Csr<URV>*
CsRegs<URV>::getImplementedCsr(CsrNumber num, bool virtualMode)
{
  auto csr = getImplementedCsr(num);
  if (not csr)
    return csr;
  if (not virtualMode)
    return csr;
  if (not csr->mapsToVirtual())
    return csr;
  return getImplementedCsr(csr->virtualCounterpart());
}


template <typename URV>
const Csr<URV>*
CsRegs<URV>::getImplementedCsr(CsrNumber num, bool virtualMode) const
{
  auto csr = getImplementedCsr(num);
  if (not csr)
    return csr;
  if (not virtualMode)
    return csr;
  if (not csr->mapsToVirtual())
    return csr;
  return getImplementedCsr(csr->virtualCounterpart());
}


template <typename URV>
bool
CsRegs<URV>::readSip(URV& value) const
{
  value = 0;
  auto sip = getImplementedCsr(CsrNumber::SIP);
  if (not sip)
    return false;

  value = effectiveSip();

  // Bits SGEIP, VSEIP, VSTIP, VSSIP are read-only zero in SIE/SIP.
  value &= ~ URV(0x1444);
  return true;
}


template <typename URV>
bool
CsRegs<URV>::readSie(URV& value) const
{
  value = 0;
  auto sie = getImplementedCsr(CsrNumber::SIE);
  if (not sie)
    return false;

  auto sieVal = sie->read();
  value = sieVal;

  auto deleg = getImplementedCsr(CsrNumber::MIDELEG);
  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  auto mvip = getImplementedCsr(CsrNumber::MVIP);

  if (deleg and mvien and mvip)
    {
      // Where MIDELEG is 0 and MVIEN is 1, SIE becomes writable.
      URV mask = mvien->read() & ~deleg->read();
      value = shadowSie_ & mask;

      // Everywhere else it is masked by MIDELEG
      mask = ~mask & deleg->read();
      value |= (sieVal & mask);
    }
  else if (deleg)
    value = sieVal & deleg->read();

  // Bits SGEIP, VSEIP, VSTIP, VSSIP are read-only zero in SIE/SIP.
  value &= ~ URV(0x1444);

  return true;
}


template <typename URV>
bool
CsRegs<URV>::readVsip(URV& value) const
{
  value = 0;
  auto vsip = getImplementedCsr(CsrNumber::VSIP);
  if (not vsip)
    return false;

  // All the bits of VSIP are always aliased to something, they are never their own
  // bits. When reading, we go read what they are aliased to.

  // For the low 12 bits, VSIP bit 1/5/9, is either aliased to HIP (2/6/10) or is
  // zero depending on HIDELEG (2/6/10).
  auto hid = getImplementedCsr(CsrNumber::HIDELEG);
  auto hidVal = hid ? hid->read() : URV(0);

  URV hipVal = 0;
  readHip(hipVal);

  URV mask = 0x444;  // HIDELEG btis controlling low 12 bits of VSIP.
  value = (hipVal & hidVal & mask) >> 1;

  // For bits 13 to 64, VSIP is aliased to SIP when HIDELEG is 1, or is aliased to
  // HVIP when HVIEN is 1, or is zero.
  URV sipVal = 0; readSip(sipVal);  // Cannot use sip->read() otherwise we miss MVIP aliasing.

  auto hvip = getImplementedCsr(CsrNumber::HVIP);
  auto hvipVal = hvip ? hvip->read() : URV(0);

  auto hvien = getImplementedCsr(CsrNumber::HVIEN);
  auto hvienVal = hvien ? hvien->read() : URV(0);

  mask = ~URV(0x1fff);             // HIDELEG/MVIEN bits controlling bits 13 to 64.
  value |= sipVal & hidVal & mask; // HIDELEG is 1, VSIP aliases SIP.
  mask = ~hidVal & hvienVal;       // Mask 1 where MIDELEG is 0 and HVIEN is 1.
  value |= hvipVal & mask;         // Where HIDELEG/HVIEN is 0/1, VSIP alaises HVIP.

  return true;
}


template <typename URV>
bool
CsRegs<URV>::readHip(URV& value) const
{
  value = 0;
  auto hip = getImplementedCsr(CsrNumber::HIP);
  if (not hip)
    return false;

  value = hip->read();

  // Bit 12 (SGEIP) of HIP is set if any bit position is set in both HGEIP and HGEIE.
  value &= ~(URV(1) << 12);  // Clear bit 12
  auto hgeip = getImplementedCsr(CsrNumber::HGEIP);
  auto hgeie = getImplementedCsr(CsrNumber::HGEIE);
  unsigned bit = (hgeip->read() & hgeie->read()) ? 1 : 0;
  value |= bit << 12;

  // Bit 10 (VSEIP) of HIP is the or of bit 10 of HVIP and HGEIP bit selected by
  // GVEIN.
  auto hstatus = getImplementedCsr(CsrNumber::HSTATUS);

  HstatusFields<URV> hsf(hstatus->read());
  unsigned vgein = hsf.bits_.VGEIN;
  bit = (hgeip->read() >> vgein) & 1;  // Bit of HGEIP selected by VGEIN
  value &= ~(URV(1) << 10);  // Clear bit 10
  value |=  bit << 10;  // Or HGEIP bit selected by GVEIN.

  // Bit 6 (VSTIP) of HIP is the or of HVIP and timer interrupt: time + htimedelta >=
  // vstimecmp.
  value &= ~(URV(1) << 6);  // Clear bit 6.
  if (virtTimerExpired())
    value |= 1 << 6;    // Or VSTIP (bit 6) if time + htimedelta >= vstimecmp.

  // Or bits 10 and 6 from HVIP
  auto hvip = getImplementedCsr(CsrNumber::HVIP);
  if (hvip)
    {
      URV hipMask = 0x440;  // Mask of bits injected into HIP from HVIP.
      value |= hvip->read() & hipMask;
    }

  return true;
}


template <typename URV>
bool
CsRegs<URV>::readMvip(URV& value) const
{
  value = 0;
  auto mvip = getImplementedCsr(CsrNumber::MVIP);
  if (not mvip)
    return false;
  value = mvip->read();

  auto mip = getImplementedCsr(CsrNumber::MIP);
  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  if (mip and mvien)
    {
      // Bit 1 is an alias to MIP when MVIEN is zero; otherwise, it is its own value.
      URV b1 = URV(0x2);
      URV mask = b1 & ~mvien->read();  // Get MIP value where mask is set.
      value = (value & ~mask) | (mip->read() & mask);

      // Bit STIE (5) of MVIP is an alias to bit 5 of MIP if bit 5 of MIP is writable.
      // Othrwise, it is zero.
      mask = URV(0x20);  // Bit 5
      value &= ~mask;  // Clear bit 5.
      if ((mip->getWriteMask() & mask) != 0)   // Bit 5 writable in mip
	value |= (mip->read() & mask);  // Set bit 5 to that of mip
    }

  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeMvip(URV value)
{
  auto mvip = getImplementedCsr(CsrNumber::MVIP);
  if (not mvip)
    return false;

  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  auto mip = getImplementedCsr(CsrNumber::MIP);

  URV mipMask = 0;  // Bits that are updated in MIP.

  if (mvien and mip)
    {
      // If aliasing is on, we write bits 1 and 5 of MIP.

      // MIP[1] aliases MVIP[1] when MVIEN[1] is zero.
      URV b1 = URV(0x2);
      mipMask |= b1 & ~mvien->read();

      // MIP[5] aliases MVIP[5] if MIP[5] is writable; otherwise MVIP[5] is zero.
      URV b5 = URV(0x20);  // Bit 5 mask
      if ((mip->getWriteMask() & b5) != 0)   // Bit 5 writable in mip
	mipMask |= b5;

      if (mipMask)
        {
          mip->write((mip->read() & ~mipMask) | (value & mipMask));
          recordWrite(CsrNumber::MIP);
        }
    }

  // In bits 0 to 12, always write bit 9, never write bit 5, and
  // always write bit 1.
  URV mvipMask = 0x200;
  //if (not mvien or ((mvien->read() & 0x2) == 0x2)) // write bit1 if not aliased.
  mvipMask |= 0x2;  // Always write bit 1 (to match RTL -- bug 4248).

  // In the remaining bits (13 to 63), always write.
  mvipMask |= ~URV(0x1fff);

  mvip->write((mvip->read() & ~mvipMask) | (value & mvipMask));
  recordWrite(CsrNumber::MVIP);
  return true;
}


template <typename URV>
void
CsRegs<URV>::updateHidelegMasks()
{
  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  auto mideleg = getImplementedCsr(CsrNumber::MIDELEG);
  auto hideleg = getImplementedCsr(CsrNumber::HIDELEG);
  if (not mvien or not mideleg or not hideleg)
    return;

  // HIDELEG is read-only-zero where MVIEN and MIDELEG are both zero. Section 5.3 of
  // interrupt spec.
  URV readMask = mvien->read() | mideleg->read();
  hideleg->setReadMask(readMask);

  if (rv32_)
    {
      auto mvienh = getImplementedCsr(CsrNumber::MVIENH);
      auto midelegh = getImplementedCsr(CsrNumber::MIDELEGH);
      auto hidelegh = getImplementedCsr(CsrNumber::HIDELEGH);
      if (not mvienh or not midelegh or not hidelegh)
        return;

      auto mask = static_cast<uint32_t>(mvienh->read() | midelegh->read());
      hidelegh->setReadMask(mask);
    }
}


template <typename URV>
URV
CsRegs<URV>::adjustTimeValue(CsrNumber num, URV value, bool virtMode) const
{
  if (not virtMode)
    return value;

  auto delta = getImplementedCsr(CsrNumber::HTIMEDELTA);
  if (num == CsrNumber::TIME)
    {
      if (delta)
	value += delta->read();
    }
  else if (num == CsrNumber::TIMEH)
    {
      auto time = getImplementedCsr(CsrNumber::TIME);
      auto deltah = getImplementedCsr(CsrNumber::HTIMEDELTAH);
      if (time and delta and deltah)
	{
	  uint64_t t64 = (uint64_t(value) << 32) | uint32_t(time->read());
	  uint64_t d64 = (uint64_t(deltah->read()) << 32) | uint32_t(delta->read());
	  t64 += d64;
	  value = t64 >> 32;
	}
    }
  return value;
}


template <typename URV>
URV
CsRegs<URV>::adjustSstateenValue(CsrNumber num, URV value, bool virtMode) const
{
  using CN = CsrNumber;

  if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    {
      CN base = CN::SSTATEEN0;
      unsigned ix = unsigned(num) - unsigned(base);

      // If a bit is zero in MSTATEEN, it becomes zero in SSTATEEN
      CsrNumber mnum = advance(CN::MSTATEEN0, ix);
      auto mcsr = getImplementedCsr(mnum);
      if (mcsr)
	  value &= mcsr->read();

      // If a bit is zero in HSTATEEN, it becomes zero in SSTATEEN
      if (virtMode)
	{
	  CsrNumber hnum = advance(CN::HSTATEEN0, ix);
	  auto hcsr = getImplementedCsr(hnum);
	  if (hcsr)
	    value &= hcsr->read();
	}
    }
  return value;
}


template <typename URV>
URV
CsRegs<URV>::adjustHstateenValue(CsrNumber num, URV value) const
{
  using CN = CsrNumber;

  if ((num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3) or
      (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H))

    {
      CN base = CN::HSTATEEN0;
      if (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H)
	base = CN::HSTATEEN0H;
      unsigned ix = unsigned(num) - unsigned(base);

      // If a bit is zero in MSTATEEN, it becomes zero in HSTATEEN
      CN mnum = CN::MSTATEEN0;
      if (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H)
        mnum = CN::MSTATEEN0H;
      mnum = advance(mnum, ix);
      auto mcsr = getImplementedCsr(mnum);
      if (mcsr)
	value &= mcsr->read();
    }
  return value;
}


template <typename URV>
URV
CsRegs<URV>::adjustScountovfValue(URV value, bool virtMode) const
{
  auto csr = getImplementedCsr(CsrNumber::MCOUNTEREN);
  assert(csr and "MCOUNTEREN not implemented");
  URV mask = csr->read();
  if (virtMode)
    {
      csr = getImplementedCsr(CsrNumber::HCOUNTEREN);
      assert(csr and "HCOUNTERN not implemented");
      mask &= csr->read();
    }
  return value & mask;
}


template <typename URV>
bool
CsRegs<URV>::readSeed(CsrNumber num, URV& value) const
{
  auto csr = getImplementedCsr(num);
  if (not csr)
    return false;

  uint16_t entropy = 0;
  if (seedKeySource_)
    {
      // Seed from the key: a read must yield the same value on every run and at both PerfApi
      // steps (execute and retire) of one instruction. The standard fixes mt19937_64's output.
      std::mt19937_64 gen(seedKeySource_());
      entropy = uint16_t(gen());
    }
  else
    {
      std::random_device rd;
      std::mt19937 gen(rd());
      std::uniform_int_distribution<int> distrib(0, 0xffff);
      entropy = distrib(gen);
    }

  // Bits 31:30 set to 2 (ES16), bits 15:0 set to entropy.
  value = (uint32_t(2) << 30) | entropy;

  return true;
}


/// Return true if the given MISELECT/SISELECT/VSISELECT register value is in range of
/// the values associated with an IMSIC. This includes the reserved subranges which
/// may be occupoed by other extensions. So this check should be done after those
/// for extensions that occupy a subset of the IMSIC range.
bool isImsicSelect(uint64_t sel)
{
  return sel <= 0xff;
}


/// Return true if the given SISELECT/VSISELECT register value is in range of the values
/// associated with Smcdeleg (counter delegation).
bool isSmcdelegSelect(uint64_t sel)
{
  return sel >= 0x40 and sel <= 0x5f;
}


/// Return true if the given MISELECT register value is in range of the values associated
/// with an ACLIC. Note that ACLIC and IMSIC are not expected to co-exist and that their
/// select-value ranges do overlap.
bool isAclicSelect(uint64_t sel)
{
  return (sel >= 0x80 and sel <= 0xff) or (sel >= 0x1000 and sel <= 0x10FF);
}


/// Return true if the given SISELECT/VSISELECT register value is in range of the values
/// associated with CTR (Control Transfer Records) logical entries 0-255 (Smctr/Ssctr).
/// Every call site below additionally gates this on "(smctrOn_ or ssctrOn_)", not
/// ssctrOn_ alone: smctr.adoc L17 makes Smctr alone ("encompasses all newly added CSRs
/// ... across all privilege levels") already sufficient to make the CTR entries
/// reachable through this indirect-CSR interface, exactly as it is for
/// sctrctl/sctrdepth/sctrstatus (see CsRegs::updateCtrImplemented).
bool isCtrEntrySelect(uint64_t sel)
{
  return sel >= 0x200 and sel <= 0x2FF;
}


template <typename URV>
bool
CsRegs<URV>::isCtrSelect(URV sel) const
{
  return (smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel);
}


template <typename URV>
bool
CsRegs<URV>::isCounterDelegSelect(URV sel) const
{
  return smcdelegOn_ and isSmcdelegSelect(sel);
}


template <typename URV>
CsrNumber
CsRegs<URV>::counterDelegTarget(CsrNumber num, URV sel) const
{
  using CN = CsrNumber;

  if (not isCounterDelegSelect(sel) or sel == 0x41)
    return num;

  // Counter index: 0 for cycle, 2 for instret, 3 to 31 for hpmcounter3 to hpmcounter31.
  auto ix = unsigned(sel - 0x40);

  if (num == CN::SIREG)
    return advance(CN::MCYCLE, ix);
  if (rv32_ and num == CN::SIREG4)
    return advance(CN::MCYCLEH, ix);

  bool high = rv32_ and num == CN::SIREG5;
  if (num != CN::SIREG2 and not high)
    return num;
  if (ix == 0)
    return high ? CN::MCYCLECFGH : CN::MCYCLECFG;
  if (ix == 2)
    return high ? CN::MINSTRETCFGH : CN::MINSTRETCFG;
  return advance(high ? CN::MHPMEVENT3H : CN::MHPMEVENT3, ix - 3);
}


// From the Smcdeleg spec:
// While the privilege mode is M or S and siselect holds a value in the range 0x40-0x5F,
// illegal-instruction exceptions are raised for the following cases:
// ⚫ attempts to access any sireg* when menvcfg.CDE = 0;
// ⚫ attempts to access sireg3 or sireg6;
// ⚫ attempts to access sireg4 or sireg5 when XLEN = 64;
// ⚫ attempts to access sireg* when siselect = 0x41, or when the counter selected by
//   siselect is not delegated to S-mode (the corresponding bit in mcounteren = 0)
// Only M and S reach readSireg* and writeSireg*: with V=1, sireg* is vsireg*.
template <typename URV>
bool
CsRegs<URV>::counterDelegAccess(CsrNumber num, URV sel, CsrNumber& target) const
{
  target = counterDelegTarget(num, sel);
  if (target == num or not menvcfgCde())
    return false;

  URV mcounteren = 0;
  if (not peek(CsrNumber::MCOUNTEREN, mcounteren) or ((mcounteren >> (sel - 0x40)) & 1) == 0)
    return false;

  auto csr = findCsr(target);
  return csr and csr->isImplemented();
}


template <typename URV>
URV
CsRegs<URV>::counterDelegMinhMask(CsrNumber target) const
{
  using CN = CsrNumber;

  // Smcntrpmf: MINH of mcyclecfg/minstretcfg. Sscofpmf: MINH of mhpmevent3 to mhpmevent31.
  bool cfg = target == CN::MCYCLECFG or target == CN::MINSTRETCFG;
  bool cfgh = target == CN::MCYCLECFGH or target == CN::MINSTRETCFGH;
  bool event = target >= CN::MHPMEVENT3 and target <= CN::MHPMEVENT31;
  bool eventh = target >= CN::MHPMEVENT3H and target <= CN::MHPMEVENT31H;

  // MINH is bit 62: in RV32, bit 30 of the high CSR.
  bool hasMinh = rv32_ ? (cfgh or eventh) : (cfg or event);
  bool roz = ((cfg or cfgh) and smcntrpmfOn_) or ((event or eventh) and cofEnabled_);
  return hasMinh and roz ? URV(1) << (8*sizeof(URV) - 2) : 0;
}


template <typename URV>
void
CsRegs<URV>::mhpmeventWritten(CsrNumber num)
{
  using CN = CsrNumber;

  updateCounterControl(num);
  if (cofEnabled_ and superEnabled_)
    {
      if (not rv32_ or (rv32_ and num >= CN::MHPMEVENT3H and num <= CN::MHPMEVENT31H))
        updateScountovfValue(num);
    }
}


template <typename URV>
bool
CsRegs<URV>::readCounterDeleg(CsrNumber num, URV sel, URV& value) const
{
  CsrNumber target{};
  if (not counterDelegAccess(num, sel, target))
    return false;

  value = findCsr(target)->read() & ~counterDelegMinhMask(target);
  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeCounterDeleg(CsrNumber num, URV sel, URV value, bool recordWr)
{
  using CN = CsrNumber;

  CsrNumber target{};
  if (not counterDelegAccess(num, sel, target))
    return false;

  auto csr = findCsr(target);
  URV minh = counterDelegMinhMask(target);
  csr->write((csr->read() & minh) | (value & ~minh));

  if ((target >= CN::MHPMEVENT3 and target <= CN::MHPMEVENT31) or
      (target >= CN::MHPMEVENT3H and target <= CN::MHPMEVENT31H))
    mhpmeventWritten(target);

  if (recordWr)
    recordWrite(num);
  return true;
}


template <typename URV>
bool
CsRegs<URV>::readMireg(URV sel, URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readMireg(sel, value);
    }

  if (imsic_ and isImsicSelect(sel))
    return imsic_->readMireg(sel, value);

  if (unsigned ix = 0; isPmaSelect(sel, ix))
    {
      // We use the read mask of PMACFG0
      auto pmacfg0 = getImplementedCsr(CsrNumber::PMACFG0);
      if (not pmacfg0)
        return false;
      URV readMask = pmacfg0->getReadMask();
      value = pmacfgVals_.at(ix) & readMask;
      return true;
    }

  if (isIprioArraySelect(sel))
    {
      // The iprio array (MSLevel.adoc) exists on every Smaia hart; without an IMSIC its
      // bytes are read-only zero. Odd selects 0x31-0x3F are illegal on RV64.
      if (sizeof(URV) == 8 and (sel & 1))
        return false;
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readMireg2(URV sel, URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG2, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readMireg2(sel, value);
    }

  if (unsigned ix = 0; isPmaSelect(sel, ix))
    {
      // We use the read mask of PMAMASK0
      auto pmamask0 = getImplementedCsr(CsrNumber::PMAMASK0);
      if (not pmamask0)
        return false;
      URV readMask = pmamask0->getReadMask();
      value = pmamaskVals_.at(ix) & readMask;
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readMireg3(URV sel, URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG3, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readMireg3(sel, value);
    }

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readMireg4(URV sel, URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG4, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readMireg4(sel, value);
    }

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readMireg5(URV sel, URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG5, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    return false;

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readMireg6(URV sel, URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG6, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    return false;

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readSireg(URV sel, URV& value, PrivilegeMode /*pm*/, bool virtMode) const
{
  value = 0;
  auto csr = getImplementedCsr(CsrNumber::SIREG, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readSireg(sel, value);
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return readCtrSource(sel, value);

  if (not imsic_ and isIprioArraySelect(sel))
    {
      // Without an IMSIC the supervisor-level iprio array is read-only zero.
      return sizeof(URV) != 8 or (sel & 1) == 0;
    }

  // Can't access counters in S-mode if ZICNTR is not enabled.
  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  // Can't access counters in S-mode if ZIHPM is not enabled.
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return readCounterDeleg(CsrNumber::SIREG, sel, value);

  if (imsic_ and isImsicSelect(sel))
    {
      unsigned guest = 0;
      if (virtMode)
        {
          auto hs = peek(CsrNumber::HSTATUS);
          HstatusFields<URV> hsf(hs);
          guest = hsf.bits_.VGEIN;
        }
      return imsic_->readSireg(virtMode, guest, sel, value);
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readSireg2(URV sel, URV& value, PrivilegeMode /*pm*/, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG2, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);

      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readSireg2(sel, value);
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return readCtrTarget(sel, value);

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return readCounterDeleg(CsrNumber::SIREG2, sel, value);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readSireg3(URV sel, URV& value, PrivilegeMode /*pm*/, bool virtMode) const
{
  auto csr = getImplementedCsr(CsrNumber::SIREG3, virtMode);
  if (not csr)
    return false;

  if (aclic_ && isAclicSelect(sel) && ! virtMode)
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readSireg3(sel, value);
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return readCtrData(sel, value);

  if (isCounterDelegSelect(sel))
    return readCounterDeleg(CsrNumber::SIREG3, sel, value);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readSireg4(URV sel, URV& value, PrivilegeMode /*pm*/, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG4, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      return aclic_->readSireg4(sel, value);
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // sireg4 is read-only 0 for the CTR entry-register range.

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return readCounterDeleg(CsrNumber::SIREG4, sel, value);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readSireg5(URV sel, URV& value, PrivilegeMode /*pm*/, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG5, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // sireg5 is read-only 0 for the CTR entry-register range.

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return readCounterDeleg(CsrNumber::SIREG5, sel, value);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readSireg6(URV sel, URV& value, PrivilegeMode /*pm*/, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG6, virtMode);
  if (not csr)
    return false;

  if (aclic_ and isAclicSelect(sel))
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // sireg6 is read-only 0 for the CTR entry-register range.

  if (isCounterDelegSelect(sel))
    return readCounterDeleg(CsrNumber::SIREG6, sel, value);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readVsireg(URV sel, URV& value, PrivilegeMode, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG, virtMode);
  if (not csr)
    return false;

  auto hs = peek(CsrNumber::HSTATUS);
  HstatusFields<URV> hsf(hs);
  unsigned guest = hsf.bits_.VGEIN;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return readCtrSource(sel, value);

  if (smcdelegOn_ and isSmcdelegSelect(sel))
    {
      // assert(0);
      // initiateException(ExceptionCause::VIRT_INST, currPc_, inst);
      return false;
    }

  if (imsic_ and isImsicSelect(sel))
    return imsic_->readSireg(true, guest, sel, value);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readVsireg2(URV sel, URV& value, PrivilegeMode, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG2, virtMode);
  if (not csr)
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return readCtrTarget(sel, value);

  if (smcdelegOn_ and isSmcdelegSelect(sel))
    {
      // assert(0);
      return false;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readVsireg3(URV sel, URV& value, PrivilegeMode, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG3, virtMode);
  if (not csr)
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return readCtrData(sel, value);

  if (smcdelegOn_ and isSmcdelegSelect(sel))
    {
      // assert(0);
      return false;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readVsireg4(URV sel, URV& value, PrivilegeMode, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG4, virtMode);
  if (not csr)
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // vsireg4 is read-only 0 for the CTR entry-register range.

  if (smcdelegOn_ and isSmcdelegSelect(sel))
    {
      // assert(0);
      return false;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readVsireg5(URV sel, URV& value, PrivilegeMode, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG5, virtMode);
  if (not csr)
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // vsireg5 is read-only 0 for the CTR entry-register range.

  if (smcdelegOn_ and isSmcdelegSelect(sel))
    {
      // assert(0);
      return false;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readVsireg6(URV sel, URV& value, PrivilegeMode, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG6, virtMode);
  if (not csr)
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // vsireg6 is read-only 0 for the CTR entry-register range.

  if (smcdelegOn_ and isSmcdelegSelect(sel))
    {
      // assert(0);
      return false;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::readMireg(URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  return readMireg(sel, value, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readMireg2(URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG2, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  return readMireg2(sel, value, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readMireg3(URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG3, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  return readMireg3(sel, value, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readMireg4(URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG4, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  return readMireg4(sel, value, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readMireg5(URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG5, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  return readMireg5(sel, value, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readMireg6(URV& value, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::MIREG6, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  return readMireg6(sel, value, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readSireg(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;
  auto csr = getImplementedCsr(CsrNumber::SIREG, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  return readSireg(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readSireg2(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG2, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  return readSireg2(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readSireg3(URV& value, PrivilegeMode pm, bool virtMode) const
{
  auto csr = getImplementedCsr(CsrNumber::SIREG3, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  return readSireg3(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readSireg4(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG4, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  return readSireg4(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readSireg5(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG5, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  return readSireg5(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readSireg6(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::SIREG6, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  return readSireg6(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readVsireg(URV& value, PrivilegeMode pm, bool virtMode) const
{
  auto csr = getImplementedCsr(CsrNumber::VSIREG, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);
  return readVsireg(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readVsireg2(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG2, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);
  return readVsireg2(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readVsireg3(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG3, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);
  return readVsireg3(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readVsireg4(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG4, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);
  return readVsireg4(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readVsireg5(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG5, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);
  return readVsireg5(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::readVsireg6(URV& value, PrivilegeMode pm, bool virtMode) const
{
  value = 0;

  auto csr = getImplementedCsr(CsrNumber::VSIREG6, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);
  return readVsireg6(sel, value, pm, virtMode);
}


template <typename URV>
bool
CsRegs<URV>::read(CsrNumber num, PrivilegeMode mode, URV& value) const
{
  using CN = CsrNumber;

  if (not isReadable(num, mode, virtMode_))
    return false;

  auto csr = getImplementedCsr(num, virtMode_);
  num = csr->getNumber();  // CSR may have been remapped from S to VS

  if (num >= CN::TDATA1 and num <= CN::TINFO)
    return readTrigger(num, mode, value);

  if (num == CN::FFLAGS or num == CN::FRM)
    {
      auto fcsr = getImplementedCsr(CN::FCSR);
      if (not fcsr)
        return false;
      value = fcsr->read();
      if (num == CN::FFLAGS)
        value = FcsrFields{value}.bits_.FFLAGS;
      else
        value = FcsrFields{value}.bits_.FRM;
      return true;
    }

  if (num == CN::SEED)
    return readSeed(num, value);

  if (num == CN::MIREG)
    return readMireg(value, virtMode_);
  if (num == CN::MIREG2)
    return readMireg2(value, virtMode_);
  if (num == CN::MIREG3)
    return readMireg3(value, virtMode_);
  if (num == CN::MIREG4)
    return readMireg4(value, virtMode_);
  if (num == CN::MIREG5)
    return readMireg5(value, virtMode_);
  if (num == CN::MIREG6)
    return readMireg6(value, virtMode_);

  if (num == CN::SIREG)
    return readSireg(value, mode, virtMode_);
  if (num == CN::SIREG2)
    return readSireg2(value, mode, virtMode_);
  if (num == CN::SIREG3)
    return readSireg3(value, mode, virtMode_);
  if (num == CN::SIREG4)
    return readSireg4(value, mode, virtMode_);
  if (num == CN::SIREG5)
    return readSireg5(value, mode, virtMode_);
  if (num == CN::SIREG6)
    return readSireg6(value, mode, virtMode_);

  if (num == CN::VSIREG)
    return readVsireg(value, mode, virtMode_);
  if (num == CN::VSIREG2)
    return readVsireg2(value, mode, virtMode_);
  if (num == CN::VSIREG3)
    return readVsireg3(value, mode, virtMode_);
  if (num == CN::VSIREG4)
    return readVsireg4(value, mode, virtMode_);
  if (num == CN::VSIREG5)
    return readVsireg5(value, mode, virtMode_);
  if (num == CN::VSIREG6)
    return readVsireg6(value, mode, virtMode_);

  if (num == CN::SIP)
    return readSip(value);
  if (num == CN::SIE)
    return readSie(value);
  if (num == CN::VSIP)
    return readVsip(value);

  if (num == CN::MTOPEI)
    {
      if (aclic_) {
	unsigned prio = 0;
	unsigned id = aclic_->topInterrupt(true, &prio, /*ignoreThreshold=*/true);
	value = URV(prio) | (URV(id) << 16);
	return true;
      }
      if (not imsic_)
	return false;
      value = imsic_->machineTopId();
      value |= value << 16;  // Bits 26:16 same as bits 10:0 as required by spec.
      return true;
    }
  if (num == CN::STOPEI)
    {
      if (aclic_) {
	unsigned prio = 0;
	unsigned id = aclic_->topInterrupt(false, &prio, /*ignoreThreshold=*/true);
	value = URV(prio) | (URV(id) << 16);
	return true;
      }
      if (not imsic_)
	return false;
      value = imsic_->supervisorTopId();
      value |= value << 16;  // Bits 26:16 same as bits 10:0 as required by spec.
      return true;
    }
  if (num == CN::VSTOPEI)
    {
      if (not imsic_)
	return false;
      const auto& hs = regs_.at(size_t(CsrNumber::HSTATUS));
      URV hsVal = hs.read();
      HstatusFields<URV> hsf(hsVal);
      unsigned vgein = hsf.bits_.VGEIN;
      if (not vgein or vgein >= imsic_->guestCount())
	return false;
      value = imsic_->guestTopId(vgein);
      value |= value << 16;  // Bits 26:16 same as bits 10;0 as required by spec.
      return true;
    }

  if (num == CN::MTOPI or num == CN::STOPI or num == CN::VSTOPI)
    {
      [[maybe_unused]] bool hvi = false;
      return readTopi(num, value, virtMode_, hvi);
    }
  if (num == CN::MTOPSI)
    return readTopsi(/*isMachine=*/true, value);
  if (num == CN::STOPSI)
    return readTopsi(/*isMachine=*/false, value);
  if (num == CN::MVIP)
    return readMvip(value);
  if (num == CN::HIP)
    return readHip(value);

  // Smnip: mistatus assembled from stored pithreshprio+sppush bits plus aliased
  // mstatus fields per spec §Smnip §"New Interrupt Status".  Layout:
  //   [0]     mie           alias of mstatus.mie
  //   [6]     sppush        owned by mistatus (set by trap, cleared by mcspspush)
  //   [7]     psppush       owned by mistatus (latched from sppush on trap)
  //   [16:8]  pithreshprio  saved mithreshold.iprio (9-bit)
  //   [18:17] FS, [20:19] VS    aliases of mstatus
  //   [26]    mpelp         alias of mstatus.mpelp
  //   [27]    mpie          alias of mstatus.mpie
  //   [29:28] mpp           alias of mstatus.mpp
  if (num == CN::MISTATUS)
    {
      URV stored = csr->read();  // bits [16:6] are owned by mistatus
      URV mstatusVal = peekMstatus();
      MstatusFields<URV> msf(mstatusVal);
      URV misVal = stored & ((URV(0x1FF) << 8) | (URV(3) << 6));
      misVal |= URV(msf.bits_.MIE)  << 0;
      misVal |= URV(msf.bits_.FS)   << 17;
      misVal |= URV(msf.bits_.VS)   << 19;
      // MPELP: on RV64 lives in mstatus bit 41; on RV32 lives in mstatush bit 9.
      if constexpr (sizeof(URV) == 8)
        misVal |= URV(msf.bits_.MPELP) << 26;
      else
        {
          URV msh = 0;
          (void) peek(CN::MSTATUSH, msh);
          misVal |= ((msh >> 9) & URV(1)) << 26;
        }
      misVal |= URV(msf.bits_.MPIE) << 27;
      misVal |= URV(msf.bits_.MPP)  << 28;
      value = misVal;
      return true;
    }
  if (num == CN::SISTATUS)
    {
      URV stored = csr->read();
      URV mstatusVal = peekMstatus();
      MstatusFields<URV> msf(mstatusVal);
      URV sstatusVal = peekSstatus(false);
      MstatusFields<URV> ssf(sstatusVal);
      URV sisVal = stored & ((URV(0x1FF) << 8) | (URV(3) << 6));
      sisVal |= URV(ssf.bits_.SIE)  << 0;
      sisVal |= URV(msf.bits_.FS)   << 17;
      sisVal |= URV(msf.bits_.VS)   << 19;
      sisVal |= URV(ssf.bits_.SPELP) << 26;
      sisVal |= URV(ssf.bits_.SPIE) << 27;
      sisVal |= URV(ssf.bits_.SPP)  << 28;
      value = sisVal;
      return true;
    }

  value = csr->read();

  if (num == CN::MIP)
    value |= intGenMip();  // Generator bits read as pending, as in Sail.
  else if (virtMode_ and (num == CN::TIME or num == CN::TIMEH))
    value = adjustTimeValue(num, value, virtMode_);  // In virt mode, time is time + htimedelta.
  else if (num >= CN::PMPADDR0 and num <= CN::PMPADDR63)
    value = adjustPmpValue(num, value);
  else if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    value = adjustSstateenValue(num, value, virtMode_);
  else if ((num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3) or
           (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H))
    value = adjustHstateenValue(num, value);
  else if (num == CN::SCOUNTOVF and mode != PrivilegeMode::Machine)
    value = adjustScountovfValue(value, virtMode_);

  return true;
}


template <typename URV>
bool
CsRegs<URV>::readSignExtend(CsrNumber number, PrivilegeMode mode, URV& value) const
{
  if (not read(number, mode, value))
    return false;
  if (value == 0)
    return true;

  auto csr = getImplementedCsr(number, virtMode_);
  URV mask = csr->getWriteMask();
  unsigned lz = std::countl_zero(mask);

  using SRV = typename std::make_signed_t<URV>;
  SRV svalue = value;
  svalue = (svalue << lz) >> lz;
  value = svalue;
  return true;
}


template <typename URV>
void
CsRegs<URV>::enableUserMode(bool flag)
{
  userEnabled_ = flag;

  using CN = CsrNumber;

  // With U-mode, MCOUNTEREN and MENVCFG (and MENVCFGH in RV32) must be implemented.
  // Without U-mode, MENVCFG/MENVCFGH do not exist and MCOUNTEREN should not exist:
  // MCOUNTEREN is kept only if the configuration file marks it as existing.
  for (auto csrn : { CN::MCOUNTEREN, CN::MENVCFG, CN::MENVCFGH })
    {
      if (csrn == CN::MENVCFGH and not rv32_)
        continue;
      auto csr = findCsr(csrn);
      bool keep = csrn == CN::MCOUNTEREN and csr->isUserEnabled();
      if (flag and csr->isUserDisabled())
        {
          std::cerr << "Warning: CSR " << csr->getName() << " must be implemented "
                    << "when U-mode is -- ignoring configuration that disables it\n";
          csr->setUserDisabled(false);
        }
      else if (not flag and not keep and csr->isUserEnabled())
        {
          std::cerr << "Warning: CSR " << csr->getName() << " does not exist "
                    << "without U-mode -- ignoring configuration that enables it\n";
          csr->setUserEnabled(false);
        }
      csr->setImplemented(flag or keep);
    }

  updateSstc();  // To activate/deactivate STIMECMP (depends on MCOUNTEREN).
  triggers_.enableMode(PrivilegeMode::User, flag);

  if (not flag)
    {
      // Value of MSTATUS.MPP may have become illegal, and MPRV and TW read-only zero.
      auto mstatus = getImplementedCsr(CN::MSTATUS);
      auto val = mstatus->read();
      auto legal = legalizeMstatus(val);
      if (legal != val)
        mstatus->poke(legal);

      relegalizeDcsr();
    }
}


template <typename URV>
void
CsRegs<URV>::enableSupervisorMode(bool flag)
{
  superEnabled_ = flag;

  using CN = CsrNumber;

  auto enableCsr = [this] (CN csrn, bool flag) {
    auto csr = findCsr(csrn);
    if (csr)
      csr->setImplemented(flag);
  };

  for (auto csrn : { CN::SSTATUS, CN::SIE, CN::STVEC, CN::SCOUNTEREN,
		     CN::SSCRATCH, CN::SEPC, CN::SCAUSE, CN::STVAL, CN::SIP,
		     CN::SENVCFG, CN::SATP, CN::MEDELEG, CN::MIDELEG,
		     CN::SCONTEXT } )
    enableCsr(csrn, flag);

  if (rv32_)
    for (auto csrn : { CN::SIEH, CN::SIPH, CN::MEDELEGH, CN::MIDELEGH } )
      enableCsr(csrn, flag);

  // SBE (bit 4 of MSTATUSH in RV32) is read-only zero if S-mode is not supported.
  if (rv32_ and not flag)
    {
      auto& msh = regs_.at(size_t(CN::MSTATUSH));
      URV sbe = URV(1) << 4;
      msh.write(msh.read() & ~sbe);
      msh.setWriteMask(msh.getWriteMask() & ~sbe);
    }

  if (hyperEnabled_)
    {
      for (auto csrn : { CN::VSSTATUS, CN::VSIE, CN::VSTVEC, CN::VSSCRATCH,
                         CN::VSEPC, CN::VSCAUSE, CN::VSTVAL, CN::VSIP, CN::VSATP } )
        enableCsr(csrn, flag);

      if (rv32_)
        for (auto csrn : { CN::VSIEH, CN::VSIPH, CN::HEDELEGH, CN::HIDELEGH } )
          enableCsr(csrn, flag);
    }
  using IC = InterruptCause;

  // In MIP/MIE, make writable bits corresponding to
  // SEIP/STIP/SSIP (supervisor external/timer/software interrupt
  // pending) when sstc is enabled and read-only-zero when supervisor
  // is disabled.
  URV sbits = ( URV(1) << unsigned(IC::S_EXTERNAL) |
		URV(1) << unsigned(IC::S_TIMER)    |
		URV(1) << unsigned(IC::S_SOFTWARE) );

  for (auto csrn : { CN::MIP, CN::MIE } )
    {
      auto csr = findCsr(csrn);
      if (csr)
	{
	  URV mask = csr->getWriteMask();
	  mask = flag? mask | sbits : mask & ~sbits;
	  csr->setWriteMask(mask);
          if (not flag)
            csr->write(csr->read() & ~sbits);  // Clear read-only-zero bits.
	}
    }

  // Make IR/TM/CY bits read only zero in MCOUNTERNE/SCOUNTEREN/HCOUNTEREN if the
  // RETIRED/TIME/CYCLE CSRs is not implemented. This is not explicitly stated in the spec
  // but it is in the lore.
  URV mask = 0;  // Least sig 3 bits of MCOUNTEREN.
  if (regs_.at(unsigned(CN::CYCLE)).isImplemented())
    mask |= 1;
  if (regs_.at(unsigned(CN::TIME)).isImplemented())
    mask |= 2;
  if (regs_.at(unsigned(CN::INSTRET)).isImplemented())
    mask |= 4;
  auto& mce = regs_.at(unsigned(CN::MCOUNTEREN));
  auto& sce = regs_.at(unsigned(CN::SCOUNTEREN));
  auto& hce = regs_.at(unsigned(CN::HCOUNTEREN));
  mce.setReadMask((mce.getReadMask() & ~URV(7)) | mask);
  sce.setReadMask((sce.getReadMask() & ~URV(7)) | mask);
  hce.setReadMask((hce.getReadMask() & ~URV(7)) | mask);

  updateSstc();                 // To activate/deactivate STIMECMP.
  updateSmcdeleg();             // To activate/deactivate SCOUNTINHIBIT.
  enableSscofpmf(cofEnabled_);  // To activate/deactivate SCOUNTOVF.
  enableSmstateen(stateenOn_);  // To activate/deactivate STATEEN CSRs.
  enableAia(aiaEnabled_);       // To activate/deactivate AIA supervisor CSRs.
  enableSdtrig(sdtrigOn_);      // To activate/deactivate SCONTEXT.
  enableSsqosid(ssqosidOn_);    // To activate/deactivate SRMCFG.
  triggers_.enableMode(PrivilegeMode::Supervisor, flag);

  if (not flag)
    {
      // Value of MSTATUS.MPP may have become illegal.
      auto mstatus = getImplementedCsr(CN::MSTATUS);
      auto val = mstatus->read();
      auto legal = legalizeMstatus(val);
      if (legal != val)
        mstatus->poke(legal);

      relegalizeDcsr();
    }
}


template <typename URV>
void
CsRegs<URV>::updateSstc()
{
  bool stce = menvcfgStce();
  URV mMask = 0;
  if (not peek(CsrNumber::MCOUNTEREN, mMask))
    return;
  bool mTm = (mMask & 2) >> 1;

  PrivilegeMode mode = (stce & mTm)? PrivilegeMode::Supervisor : PrivilegeMode::Machine;

  auto stimecmp = findCsr(CsrNumber::STIMECMP);
  if (sstcEnabled_ and not stimecmp->isImplemented())
    stimecmp->setImplemented(true);
  stimecmp->setPrivilegeMode(mode);
  stimecmp->setHypervisor(stce);
  if (rv32_)
    {
      auto stimecmph = findCsr(CsrNumber::STIMECMPH);
      if (sstcEnabled_ and not stimecmph->isImplemented())
	stimecmph->setImplemented(true);
      stimecmph->setPrivilegeMode(mode);
      stimecmp->setHypervisor(stce);
    }

  if (superEnabled_)
    {
      // S_TIMER bit in MIP is read-only if stimecmp is implemented and
      // writeable if it is not.
      auto mip = findCsr(CsrNumber::MIP);
      if (mip)
	{
	  URV mask = mip->getWriteMask();
	  URV stBit = URV(1) << unsigned(InterruptCause::S_TIMER);
	  bool readOnly = stce;
	  mask = readOnly? mask & ~stBit : mask | stBit;
	  mip->setWriteMask(mask);
	}
    }

  auto hMask = peek(CsrNumber::HCOUNTEREN);
  bool hTm = (hMask & 2) >> 1;
  bool hstce = henvcfgStce();

  auto vstimecmp = findCsr(CsrNumber::VSTIMECMP);
  vstimecmp->setImplemented(sstcEnabled_ and hyperEnabled_);
  vstimecmp->setPrivilegeMode(mode);
  if (rv32_)
    {
      auto vstimecmph = findCsr(CsrNumber::VSTIMECMPH);
      vstimecmph->setImplemented(sstcEnabled_ and hyperEnabled_);
      vstimecmph->setPrivilegeMode(mode);
    }

  if (stce)
    {
      bool noVs = not (hstce and hTm);
      stimecmp->setHypervisor(noVs);
      if (rv32_)
	findCsr(CsrNumber::STIMECMPH)->setHypervisor(noVs);
    }

  // If henvcfg.VSTCE is cleared, we also clear the VSTIP bit. This is
  // unspecified behavior and we do this to match RTL.
  auto mip = findCsr(CsrNumber::MIP);
  if (mip and not hstce)
    {
      URV mask = URV(1) << URV(InterruptCause::VS_TIMER);
      auto hvip = findCsr(CsrNumber::HVIP);
      URV vstip = hvip? hvip->read() : 0;
      mip->poke((mip->read() & ~mask) | (vstip & mask));
      hyperWrite(mip);
    }
}


template <typename URV>
void
CsRegs<URV>::updateSsp()
{
  auto ssp = getImplementedCsr(CsrNumber::SSP);
  if (not ssp)
    return;

  bool mSse = menvcfgSse();
  bool hSse = henvcfgSse() and mSse;
  bool sSse = senvcfgSse() and mSse;

  // MENVCFG.SSE clear implies HENVCFG.SSE is read-only-zero.
  // FIX: Should we clear SSE bit when it becomes read-only-zero?
  auto henvcfg = findCsr(CsrNumber::HENVCFG); 
  URV mask = henvcfg->getReadMask();
  henvcfg->setReadMask((mask & ~URV(0x8)) | (mSse << 3));
  URV wmask = henvcfg->getWriteMask();
  henvcfg->setWriteMask((wmask & ~URV(0x8)) | (mSse << 3));

  // MENVCFG.SSE clear implies SENVCFG.SSE is read-only-zero.
  // HENVCFG.SSE clear and V implies SENVCFG.SSE is read-only-zero and is read only.
  auto senvcfg = findCsr(CsrNumber::SENVCFG);
  mask = senvcfg->getReadMask();
  bool roz = (not mSse) or (virtMode_ and not hSse);
  bool bit = not roz;
  senvcfg->setReadMask((mask & ~URV(0x8)) | (bit << 3));

  wmask = senvcfg->getWriteMask();
  bool ro = (virtMode_ and not hSse);
  bit = mSse and not ro;
  senvcfg->setWriteMask((wmask & ~URV(0x8)) | (bit << 3));

  // SSP accessibility follows effective xSSE:
  // - M-mode never has shadow stack access
  // - U access requires SENVCFG.SSE
  // - VU access requires both HENVCFG.SSE and SENVCFG.SSE
  // - Otherwise SSP remains supervisor-qualified
  PrivilegeMode mode = PrivilegeMode::Machine;
  if (mSse)
    {
      bool ugate = virtMode_ ? (hSse and sSse) : sSse;
      mode = ugate ? PrivilegeMode::User : PrivilegeMode::Supervisor;
    }
  ssp->setPrivilegeMode(mode);
  ssp->setHypervisor(not hSse);
}


template <typename URV>
void
CsRegs<URV>::updateSmcdeleg()
{
  auto sci = findCsr(CsrNumber::SCOUNTINHIBIT);
  if (not sci)
    return;

  bool cde = menvcfgCde();

  using enum PrivilegeMode;
  auto mode = Machine;
  if (cde)
    mode = Supervisor;

  if (smcdelegOn_)
    sci->setImplemented(cde);

  sci->setPrivilegeMode(mode);
}


template <typename URV>
void
CsRegs<URV>::enableHypervisorMode(bool flag)
{
  hyperEnabled_ = flag;

  using CN = CsrNumber;

  auto enableCsr = [this] (CN csrn, bool flag) {
    auto csr = findCsr(csrn);
    if (csr)
      csr->setImplemented(flag);
  };

  for (auto csrn : { CN::HSTATUS, CN::HEDELEG, CN::HIDELEG, CN::HIE, CN::HCOUNTEREN,
	CN::HGEIE, CN::HTVAL, CN::HIP, CN::HVIP, CN::HTINST, CN::HGEIP, CN::HENVCFG,
	CN::HGATP, CN::HCONTEXT, CN::HTIMEDELTA, CN::MTINST, CN::HCONTEXT } )
    enableCsr(csrn, flag);

  if (rv32_)
    for (auto csrn : { CN::HENVCFGH, CN::HTIMEDELTAH, CN::HEDELEGH } )
      enableCsr(csrn, flag);

  if (superEnabled_)
    for (auto csrn : { CN::VSSTATUS, CN::VSIE, CN::VSTVEC, CN::VSSCRATCH,
		       CN::VSEPC, CN::VSCAUSE, CN::VSTVAL, CN::VSIP, CN::VSATP })
      enableCsr(csrn, flag);

  for (auto csrn : customH_)
    enableCsr(csrn, flag);

  // Enable/disable MPV and GVA bits
  {
    uint64_t hyperBits = 0;
    Csr<URV>* mstatus = nullptr;
    if (not rv32_)
      {
	hyperBits = uint64_t(0x3) << 38;
	mstatus = findCsr(CN::MSTATUS);
      }
    else
      {
	hyperBits = 0x3 << 6;
	mstatus = findCsr(CN::MSTATUSH);
      }

    if (not flag)
      mstatus->write(mstatus->read() & ~hyperBits);  // Clear MPV and GVA.

    URV mask = mstatus->getWriteMask();
    mask = flag? (mask | hyperBits) : (mask & ~hyperBits);
    mstatus->setWriteMask(mask);

    mask = mstatus->getReadMask();
    mask = flag? (mask | hyperBits) : (mask & ~hyperBits);
    mstatus->setReadMask(mask);
  }

  // Enable/disable MNSTATUS.MNPV bit
  {
    MnstatusFields mnf{0};
    mnf.bits_.MNPV = 1;
    URV mnpvBit = URV(mnf.value_);

    auto mnstatus = findCsr(CN::MNSTATUS);
    if (mnstatus)
      {
        if (not flag)
          mnstatus->write(mnstatus->read() & ~mnpvBit);  // Clear MNPV.

        URV mask = mnstatus->getWriteMask();
        mask = flag? (mask | mnpvBit) : (mask & ~mnpvBit);
        mnstatus->setWriteMask(mask);

        mask = mnstatus->getReadMask();
        mask = flag? (mask | mnpvBit) : (mask & ~mnpvBit);
        mnstatus->setReadMask(mask);
      }
  }

  if (not flag)
    relegalizeDcsr();  // Clear dcsr.V.

  // Bits correspondig to VSEIP, VSTIP, VSSIP, and SGEIP.
  URV vsBits = 0x444;
  URV sgBit = geilen_ ? 0x1000 : 0;  // Bit SGEIP

  auto csr = findCsr(CN::MIDELEG);
  if (flag)
    {
      // Make VSEIP, VSTIP, and VSSIP and posibly SGEIP read-only one.
      URV rooMask = vsBits | sgBit;  // Bits to be made read-only-one.
      csr->setWriteMask(csr->getWriteMask() | rooMask); // Make bits writeable.
      csr->setReadMask(csr->getReadMask() | rooMask);  // Open for reading.
      csr->write(csr->read() | rooMask);  // Set bits to one.
      csr->setWriteMask(csr->getWriteMask() & ~rooMask); // Make bits read-only.
    }
  else
    {
      // Make VSEIP, VSTIP, VSSIP, and SGEIP read only zero.
      auto mask = csr->getReadMask();
      mask &= ~URV(0x1444);
      csr->setReadMask(mask);
    }

  if (flag)
    {
      updateVsieVsipMasks();
    }

  // If hypervisor is off, related bits in MEDELEG are read-only-zero (bits 23:20 and 10).
  csr = findCsr(CN::MEDELEG);
  if (csr)
    {
      URV bits = URV(0xf) << 20;  // Bits 23:20
      bits |= URV(1) << 10;       // Bit 10
      auto mask = csr->getReadMask();
      csr->setReadMask(flag ? (mask | bits) : (mask & ~bits));
    }

  // Bit MIP.VSSIP is writeable if hypervisor is enabled, otherwise it is read-only-zero.
  csr = findCsr(CN::MIP);
  if (csr)
    {
      URV bit = 0x4;
      auto mask = csr->getWriteMask();
      csr->setWriteMask(flag ? (mask | bit) : (mask & ~bit));
      mask = csr->getReadMask();
      csr->setReadMask(flag ? (mask | bit) : (mask & ~bit));
    }

  // In MIE, bits VSEIE, VSTIE, VSSIE, and SGEIE become read-only-zero if no hypervisor.
  csr = findCsr(CN::MIE);
  if (csr)
    {
      URV bits = 0x1444;
      auto mask = csr->getReadMask();
      csr->setReadMask(flag ? (mask | bits) : (mask & ~bits));
      if (not flag)
	csr->write(csr->read()); // Clear bits in CSR that are now read-only-zero.
      mask = csr->getWriteMask();
      csr->setWriteMask(flag ? (mask | bits) : (mask & ~bits));
    }

  updateSstc();                // To activate/deactivate VSTIMECMP.
  updateSmcdeleg();            // To activate/deactivate SCOUNTINHIBIT.
  enableSmstateen(stateenOn_); // To activate/deactivate STATEEN CSRs.
  enableAia(aiaEnabled_);      // To activate/deactivate AIA hypervisor CSRs.
  enableSdtrig(sdtrigOn_);     // To activate/deactivate HCONTEXT.
  enableSsqosid(ssqosidOn_);   // To activate/deactivate SRMCFG.
  enableSsctr(ssctrOn_);       // To activate/deactivate VSCTRCTL.
  updateMtval2();              // To activate/deactivate MTVAL2.
  updateVsstatusSdt();         // VSSTATUS.SDT depends on H.

  triggers_.enableHypervisor(flag);
  updateHidelegMasks();
  updateMhpmeventHyperInhMasks(flag);
}


template <typename URV>
void
CsRegs<URV>::updateMhpmeventHyperInhMasks(bool flag)
{
  using CN = CsrNumber;

  if (not cofEnabled_)
    return;

  // Stored VSINH/VUINH values are retained while masked so that they reappear when
  // misa.H is set again, as with the write-enable and read gating of the hardware.
  MhpmeventFields inh{0};
  inh.bits_.VSINH = 1;
  inh.bits_.VUINH = 1;
  URV hyperInh = rv32_ ? URV(inh.value_ >> 32) : URV(inh.value_);

  for (unsigned i = 0; i < mhpmeventCount_; ++i)
    {
      auto csr = findCsr(advance(rv32_ ? CN::MHPMEVENT3H : CN::MHPMEVENT3, i));
      if (not csr)
        continue;

      URV& savedWrite = mhpmeventHyperInhWriteMask_.at(i);
      URV& savedPoke = mhpmeventHyperInhPokeMask_.at(i);
      URV& savedRead = mhpmeventHyperInhReadMask_.at(i);
      if (flag)
        {
          csr->setWriteMask(csr->getWriteMask() | savedWrite);
          csr->setPokeMask(csr->getPokeMask() | savedPoke);
          csr->setReadMask(csr->getReadMask() | savedRead);
          savedWrite = savedPoke = savedRead = 0;
        }
      else
        {
          savedWrite |= csr->getWriteMask() & hyperInh;
          savedPoke |= csr->getPokeMask() & hyperInh;
          savedRead |= csr->getReadMask() & hyperInh;
          csr->setWriteMask(csr->getWriteMask() & ~hyperInh);
          csr->setPokeMask(csr->getPokeMask() & ~hyperInh);
          csr->setReadMask(csr->getReadMask() & ~hyperInh);
        }
    }
}


template <typename URV>
void
CsRegs<URV>::enableSmdbltrp(bool flag)
{
  if (flag and smdbltrpOn_)
    return;  // Already enabled.
  smdbltrpOn_ = flag;

  // MDT is bit 42 of mstatus (RV64) or bit 10 of mstatush (RV32).
  // Per spec: WARL field, reset value 1, writable by software.
  using CN = CsrNumber;
  Csr<URV>* mstatus = nullptr;
  uint64_t mdtBit = 0;

  if (not rv32_)
    {
      mdtBit = uint64_t(1) << 42;
      mstatus = findCsr(CN::MSTATUS);
    }
  else
    {
      mdtBit = uint64_t(1) << 10;   // Bit 10 of mstatush = bit 42 of RV64 mstatus.
      mstatus = findCsr(CN::MSTATUSH);
    }

  if (not mstatus)
    return;

  URV mask = mstatus->getWriteMask();
  mask = flag ? (mask | URV(mdtBit)) : (mask & ~URV(mdtBit));
  mstatus->setWriteMask(mask);

  mask = mstatus->getReadMask();
  mask = flag ? (mask | URV(mdtBit)) : (mask & ~URV(mdtBit));
  mstatus->setReadMask(mask);

  // Spec: "Upon reset, the MDT field is set to 1."
  if (flag)
    mstatus->write(mstatus->read() | URV(mdtBit));
  else
    mstatus->write(mstatus->read() & ~URV(mdtBit));
}


template <typename URV>
void
CsRegs<URV>::enableSsdbltrp(bool flag)
{
  ssdbltrpOn_ = flag;

  // MENVCFG.DTE exists only if Ssdbltrp is implemented (machine.adoc §menvcfg).
  enableMenvcfgDte(flag);

  // SDT and HENVCFG.DTE follow the current value of MENVCFG.DTE.
  enableSdt(flag and menvcfgDte());
  updateVsstatusSdt();
  updateMtval2();
}


template <typename URV>
void
CsRegs<URV>::updateMtval2()
{
  // H defines MTVAL2 (hypervisor.adoc §mtval2) and Ssdbltrp requires it
  // (norm:mtval2_Ssdbltrp); with MENVCFG.DTE clear the hart behaves as though
  // Ssdbltrp is not implemented (norm:menvcfg_dte_op). MENVCFG.DTE reads zero
  // when Ssdbltrp is not implemented.
  auto mtval2 = findCsr(CsrNumber::MTVAL2);
  if (mtval2)
    mtval2->setImplemented(hyperEnabled_ or menvcfgDte());
}


template <typename URV>
void
CsRegs<URV>::updateVsstatusSdt()
{
  // VSSTATUS.SDT (bit 24) is read-only zero when HENVCFG.DTE is zero (hypervisor.adoc
  // §henvcfg).
  uint64_t value = 0;
  bool flag = (ssdbltrpOn_ and hyperEnabled_ and read64(CsrNumber::HENVCFG, value) and
               HenvcfgFields<uint64_t>(value).bits_.DTE);

  URV sdtBit = URV(1) << 24;
  auto& vsstatus = regs_.at(size_t(CsrNumber::VSSTATUS));

  URV mask = vsstatus.getWriteMask();
  vsstatus.setWriteMask(flag ? (mask | sdtBit) : (mask & ~sdtBit));

  mask = vsstatus.getReadMask();
  vsstatus.setReadMask(flag ? (mask | sdtBit) : (mask & ~sdtBit));
}


template <typename URV>
void
CsRegs<URV>::enableSdt(bool flag)
{
  using CN = CsrNumber;

  // When MENVCFG.DTE is zero, HENVCFG.DTE and SDT are read-only zero (machine.adoc
  // §menvcfg).
  if (rv32_)
    {
      HenvcfghFields<uint32_t> hf{uint32_t(regs_.at(size_t(CN::HENVCFGH)).getReadMask())};
      hf.bits_.DTE = flag;
      regs_.at(size_t(CN::HENVCFGH)).setReadMask(hf.value_);

      hf = uint32_t(regs_.at(size_t(CN::HENVCFGH)).getWriteMask());
      hf.bits_.DTE = flag;
      regs_.at(size_t(CN::HENVCFGH)).setWriteMask(hf.value_);
    }
  else
    {
      HenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::HENVCFG)).getReadMask()};
      hf.bits_.DTE = flag;
      regs_.at(size_t(CN::HENVCFG)).setReadMask(hf.value_);

      hf = regs_.at(size_t(CN::HENVCFG)).getWriteMask();
      hf.bits_.DTE = flag;
      regs_.at(size_t(CN::HENVCFG)).setWriteMask(hf.value_);
    }

  // SDT is bit 24 of mstatus (RV64 and RV32). Reset value is 0.
  uint64_t sdtBit = uint64_t(1) << 24;

  auto mstatus = findCsr(CN::MSTATUS);
  if (not mstatus)
    return;

  URV mask = mstatus->getWriteMask();
  mask = flag ? (mask | URV(sdtBit)) : (mask & ~URV(sdtBit));
  mstatus->setWriteMask(mask);

  mask = mstatus->getReadMask();
  mask = flag ? (mask | URV(sdtBit)) : (mask & ~URV(sdtBit));
  mstatus->setReadMask(mask);

  // SDT reset value is 0 (no change to current value needed).

  // sstatus is a restricted view of mstatus; its readMask must also expose SDT
  // so that "csrr t0, sstatus" returns the current SDT value (supervisor.adoc
  // §sstatus). Update all three masks to match the mstatus update above.
  auto sstatus = findCsr(CN::SSTATUS);
  if (sstatus)
    {
      URV smask = sstatus->getReadMask();
      smask = flag ? (smask | URV(sdtBit)) : (smask & ~URV(sdtBit));
      sstatus->setReadMask(smask);

      smask = sstatus->getWriteMask();
      smask = flag ? (smask | URV(sdtBit)) : (smask & ~URV(sdtBit));
      sstatus->setWriteMask(smask);
    }
}


template <typename URV>
void
CsRegs<URV>::enableRvf(bool flag)
{
  for (auto csrn : { CsrNumber::FCSR, CsrNumber::FFLAGS, CsrNumber::FRM } )
    {
      auto csr = findCsr(csrn);
      if (not csr)
        {
          std::cerr << "Error: enableRvf: CSR number 0x"
                    << std::hex << URV(csrn) << std::dec << " undefined\n";
          assert(0 && "Error: Assertion failed");
        }
      else if (not csr->isImplemented())
        csr->setImplemented(flag);
    }

  // If neither F or S extension is enabled then FS bits in MSTATUS are
  // read only zero; otherwise, they are readable.
  auto mstatus = findCsr(CsrNumber::MSTATUS);
  if (mstatus)
    {
      MstatusFields<URV> fields(mstatus->getReadMask());
      fields.bits_.FS = 0;

      if (flag or superEnabled_)
	fields.bits_.FS = ~ fields.bits_.FS;
      mstatus->setReadMask(fields.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSscofpmf(bool flag)
{
  cofEnabled_ = flag;
  updateMhpmeventHyperInhMasks(hyperEnabled_);  // Mask VSINH/VUINH if H is off.

  auto csrn = CsrNumber::SCOUNTOVF;
  auto csr = findCsr(csrn);
  if (not csr)
    {
      std::cerr << "Error: enableSscofpmf: CSR number 0x"
		<< std::hex << URV(csrn) << std::dec << " is not defined\n";
      assert(0 && "Error: Assertion failed");
    }
  else
    csr->setImplemented(flag & superEnabled_);

  // MHPMEVENT3H to MHPMEVENT31H exist only with Sscofpmf.
  if (rv32_)
    for (unsigned i = 0; i < mhpmeventCount_; ++i)
      {
        auto hcsr = findCsr(advance(CsrNumber::MHPMEVENT3H, i));
        if (hcsr)
          hcsr->setImplemented(flag);
      }

  // Add CSR fields.
  std::vector<typename Csr<URV>::Field> hpm = {{"zero", 3}};
  for (unsigned i = 3; i <= 31; ++i)
    hpm.push_back({"HPM" + std::to_string(i), 1});
  setCsrFields(csrn, hpm);

  // Mask/unmask LCOF bits
  for (auto csrn : {CsrNumber::MIE, CsrNumber::MIP, CsrNumber::SIE, CsrNumber::SIP})
    {
      auto csr = findCsr(csrn);
      if (csr)
	{
	  auto lcof = URV(1) << URV(InterruptCause::LCOF);
	  if (flag)
	    {
	      csr->setWriteMask(csr->getWriteMask() | lcof);
	      csr->setReadMask(csr->getReadMask() | lcof);
	    }
	  else
	    {
	      csr->setWriteMask(csr->getWriteMask() & ~lcof);
	      csr->setReadMask(csr->getReadMask() & ~lcof);
	    }
	}
    }

  // Smctr/Ssctr's xCTRCTL.LCOFIFRZ (bit 12) is only meaningful together with Sscofpmf's LCOF
  // interrupt -- toggle its write/poke/read mask bit on/off together with cofEnabled_.
  // SCTRCTL ties to MCTRCTL's storage but keeps its own write/poke/read masks (it
  // independently hides the M/MTE bits), so both CSR objects' masks need the same toggle --
  // note SCTRCTL (unlike MCTRCTL) has an explicitly narrowed read mask, so skipping the
  // read-mask toggle there would make a written LCOFIFRZ bit unreadable through sctrctl.
  // VSCTRCTL is independent storage (not tied to MCTRCTL) but must track the same toggle:
  // smctr.adoc L170 requires vsctrctl's optional fields to match sctrctl's, so vsctrctl's
  // LCOFIFRZ must come and go with cofEnabled_ exactly like sctrctl's does, not be
  // hardwired on regardless of Sscofpmf (see vsctrctlMask's base definition below, which
  // deliberately excludes bit 12 so this loop is the only place that sets it).
  for (auto csrn : {CsrNumber::MCTRCTL, CsrNumber::SCTRCTL, CsrNumber::VSCTRCTL})
    {
      auto csr = findCsr(csrn);
      if (csr)
	{
	  URV lcofifrz = URV(1) << 12;
	  if (flag)
	    {
	      csr->setWriteMask(csr->getWriteMask() | lcofifrz);
	      csr->setPokeMask(csr->getPokeMask() | lcofifrz);
	      csr->setReadMask(csr->getReadMask() | lcofifrz);
	    }
	  else
	    {
	      csr->setWriteMask(csr->getWriteMask() & ~lcofifrz);
	      csr->setPokeMask(csr->getPokeMask() & ~lcofifrz);
	      csr->setReadMask(csr->getReadMask() & ~lcofifrz);
	    }
	}
    }

  mPerfRegs_.enableOverflow(flag);
  if (flag and not mPerfRegs_.ovfCallback_)
    {
      // Define callback to be invoked when a counter overflows. The
      // callback sets the LCOF bit of the MIP CSR.
      mPerfRegs_.ovfCallback_ = [this](unsigned ix) {
        this->perfCounterOverflowed(ix);
      };
    }

  updateLcofMask();
}


template <typename URV>
void
CsRegs<URV>::perfCounterOverflowed(unsigned ix)
{
  assert(ix < 29);

  // Get value of MHPMEVENT CSR corresponding to counter.
  uint64_t mhpmVal = 0;
  if (not this->getMhpmeventValue(ix, mhpmVal))
    return; // Should not happen.

  MhpmeventFields fields(mhpmVal);
  if (fields.bits_.OF)
    return;   // Overflow bit already set: No interrupt.

  fields.bits_.OF = 1;

  CsrNumber evnum = advance(CsrNumber::MHPMEVENT3, ix);
  if (rv32_)
    evnum = advance(CsrNumber::MHPMEVENT3H, ix);
  auto event = this->findCsr(evnum);
  if (not event)
    {
      assert(0 && "Error: Assertion failed");
      return;
    }

  if (rv32_)
    {
      event->poke(fields.value_ >> 32);
      if (superEnabled_)
        updateScountovfValue(evnum);
    }
  else
    {
      event->poke(fields.value_);
      if (superEnabled_)
        updateScountovfValue(evnum);
    }
  this->recordWrite(evnum);

  auto mip = this->findCsr(CsrNumber::MIP);
  if (mip)
    {
      URV newVal = mip->read() | (1 << URV(InterruptCause::LCOF));
      mip->poke(newVal);
      recordWrite(CsrNumber::MIP);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSmctr(bool flag)
{
  smctrOn_ = flag;
  auto csr = findCsr(CsrNumber::MCTRCTL);
  if (csr)
    csr->setImplemented(flag);
  updateCtrImplemented();
}


template <typename URV>
void
CsRegs<URV>::enableSsctr(bool flag)
{
  ssctrOn_ = flag;
  updateCtrImplemented();
}


template <typename URV>
void
CsRegs<URV>::updateCtrImplemented()
{
  // smctr.adoc L17: "The machine-level extension, Smctr, encompasses all newly added
  // CSRs, instructions, and behavior modifications for a hart across all privilege
  // levels" -- so Smctr alone (even with Ssctr disabled) already implements the
  // S-level CTR CSRs (sctrctl/sctrdepth/sctrstatus), not just mctrctl. L17's Ssctr
  // clause ("essentially identical to Smctr, except that it excludes machine-level
  // CSRs ... not intended to be directly accessible at the supervisor level") makes
  // Ssctr alone independently sufficient for the same S-level CSRs, without requiring
  // Smctr. Either extension is therefore sufficient on its own to implement
  // sctrctl/sctrdepth/sctrstatus; only mctrctl remains Smctr-exclusive (Ssctr's own
  // carve-out excludes it).
  bool sLevel = smctrOn_ or ssctrOn_;

  using enum CsrNumber;
  for (auto csrn : { SCTRCTL, SCTRDEPTH, SCTRSTATUS })
    {
      auto csr = findCsr(csrn);
      if (csr)
        csr->setImplemented(sLevel);
    }

  // VSCTRCTL additionally requires the H extension -- mirrors the vstimecmp precedent
  // (CsRegs.cpp updateSstc/enableHypervisorMode), which is why enableHypervisorMode also
  // calls enableSsctr(ssctrOn_) again whenever hyperEnabled_ toggles. Gated on sLevel
  // (not ssctrOn_ alone) for the same reason the S-level CSRs above are: VS is a
  // privilege level Smctr's "across all privilege levels" scope already covers.
  bool hflag = hyperEnabled_ and sLevel;
  auto vsctrctl = findCsr(VSCTRCTL);
  if (vsctrctl)
    vsctrctl->setImplemented(hflag);
}


template <typename URV>
void
CsRegs<URV>::clearCtrEntries()
{
  for (auto& entry : ctrEntries_)
    entry = CtrEntry{};
}


template <typename URV>
void
CsRegs<URV>::resetCtrCycleCounter()
{
  ctrCycleCounter_ = 0;
  ctrCcv_ = false;
}


template <typename URV>
void
CsRegs<URV>::updateCtrDepth()
{
  URV val = peek(CsrNumber::SCTRDEPTH);
  switch (val & URV(0x7))
    {
    case 0b000: ctrDepth_ = 16;  break;
    case 0b001: ctrDepth_ = 32;  break;
    case 0b010: ctrDepth_ = 64;  break;
    case 0b011: ctrDepth_ = 128; break;
    case 0b100: ctrDepth_ = 256; break;
    default: break;  // Reserved: legalizeSctrdepth already rejects these; leave unchanged.
    }

  // smctr.adoc L250: "Bits above those needed to represent depth-1 ... are read-only 0" and
  // "On depth changes, WRPTR holds an unspecified but legal value." A depth change must force
  // WRPTR back into a legal value for the *new* depth immediately -- otherwise a stale WRPTR
  // left over from a larger depth would keep reading back with illegal nonzero bits above the
  // new depth's live range until some unrelated future SCTRSTATUS write happened to touch it.
  // Mask to the new ctrWrptrMask() the same way legalizeSctrstatus() masks on a direct
  // SCTRSTATUS write, and commit via poke() the same way incrementCtrWrptr()/
  // decrementCtrWrptr() commit other hardware-driven (non-software-write) SCTRSTATUS changes.
  auto csr = findCsr(CsrNumber::SCTRSTATUS);
  if (csr)
    {
      URV mask = URV(ctrWrptrMask());
      URV cur = csr->read();
      URV wrptr = cur & URV(0xff) & mask;
      URV newVal = (cur & ~URV(0xff)) | wrptr;
      if (newVal != cur)
        {
          csr->poke(newVal);
          recordWrite(CsrNumber::SCTRSTATUS);
        }
    }
}


template <typename URV>
unsigned
CsRegs<URV>::ctrWrptrMask() const
{
  return ctrDepth_ - 1;  // ctrDepth_ is always a power of two.
}


template <typename URV>
void
CsRegs<URV>::incrementCtrWrptr()
{
  auto csr = findCsr(CsrNumber::SCTRSTATUS);
  if (not csr)
    return;
  unsigned mask = ctrWrptrMask();
  unsigned wrptr = unsigned(csr->read()) & 0xff;
  wrptr = (wrptr + 1) & mask;
  URV newVal = (csr->read() & ~URV(0xff)) | URV(wrptr);
  csr->poke(newVal);
  recordWrite(CsrNumber::SCTRSTATUS);
}


template <typename URV>
void
CsRegs<URV>::decrementCtrWrptr()
{
  auto csr = findCsr(CsrNumber::SCTRSTATUS);
  if (not csr)
    return;
  unsigned mask = ctrWrptrMask();
  unsigned wrptr = unsigned(csr->read()) & 0xff;
  wrptr = (wrptr - 1) & mask;
  URV newVal = (csr->read() & ~URV(0xff)) | URV(wrptr);
  csr->poke(newVal);
  recordWrite(CsrNumber::SCTRSTATUS);
}


template <typename URV>
void
CsRegs<URV>::setCtrFrozen(bool flag)
{
  // smctr.adoc L720-L752: hardware sets FROZEN as a side effect of a qualifying LCOFI/
  // breakpoint trap. Preserve WRPTR (bits 7:0) and every other bit unchanged -- only
  // bit 31 (FROZEN) is touched. Mirrors incrementCtrWrptr()/decrementCtrWrptr()'s own
  // poke()-based commit for hardware-driven SCTRSTATUS changes (not the ordinary
  // software-write/legalization path).
  auto csr = findCsr(CsrNumber::SCTRSTATUS);
  if (not csr)
    return;
  URV val = csr->read();
  if (flag)
    val |= URV(1) << 31;
  else
    val &= ~(URV(1) << 31);
  csr->poke(val);
  recordWrite(CsrNumber::SCTRSTATUS);
}


template <typename URV>
uint16_t
CsRegs<URV>::encodeCtrCycleCount(uint64_t counter) const
{
  // This build implements a 3-bit CCE (CCE values 0-7; the Cycle Counter Size Options
  // table at smctr.adoc L661-672 pairs a 3-bit CCE with a 19-bit-significant counter and
  // a saturated max elapsed-cycle value of 524224 -- i.e. "N implemented CCE bits" means
  // CCE itself may range over the full N-bit span [0, 2^N - 1], not merely [0, N]).
  static constexpr unsigned CceBits = 3;
  static constexpr unsigned CceMax  = (1u << CceBits) - 1u;  // 7

  unsigned cce = 0;
  unsigned ccm = 0;

  if (counter < 4096)
    {
      cce = 0;
      ccm = unsigned(counter) & 0xfffu;
    }
  else
    {
      unsigned msb = 63 - unsigned(__builtin_clzll(counter));  // index of MSB (counter != 0 here)
      unsigned cceVal = msb - 11;
      if (cceVal > CceMax)
        {
          // Saturate: counter exceeds what a CceBits-wide CCE can represent (spec L683:
          // "The CC value saturates when all implemented bits in CCM and CCE are 1").
          cce = CceMax;
          ccm = 0xfffu;
        }
      else
        {
          cce = cceVal;
          ccm = unsigned((counter >> (cce - 1)) & 0xfffu);
        }
    }

  return uint16_t((cce << 12) | (ccm & 0xfffu));
}


template <typename URV>
void
CsRegs<URV>::ctrPushEntry(uint64_t source, uint64_t target, unsigned type, bool misp,
                           bool rasemuCall)
{
  auto csr = findCsr(CsrNumber::SCTRSTATUS);
  if (not csr)
    return;

  unsigned wrptr = unsigned(csr->read()) & 0xff;
  unsigned y = wrptr & ctrWrptrMask();

  // smctr.adoc L652/L685: CCV reflects the validity of the interval that is ending now
  // (false for the first record following an xctrctl write or SCTRCLR, since those reset
  // CtrCycleCounter/ctrCcv_ via resetCtrCycleCounter()). CC is the encoded elapsed-cycle
  // count for that same just-ended interval.
  //
  // smctr.adoc L720-723: a RAS-emulation call (rasemuCall=true) instead always records
  // CCV=0, regardless of ctrCcv_ -- the spec's sanctioned simplification in place of
  // restoring a popped return's CC back into CtrCycleCounter (see ctrPushEntry's own doc
  // comment in CsRegs.hpp for the full rationale).
  bool ccv = rasemuCall ? false : ctrCcv_;
  uint16_t cc = encodeCtrCycleCount(ctrCycleCounter_);

  ctrEntries_.at(y) = CtrEntry{true, source, target, misp, type, ccv, cc};
  incrementCtrWrptr();

  // Start the next inter-record interval: absent an intervening xctrctl-write/SCTRCLR
  // reset event, every subsequent record is valid again (spec L685: CCV is only forced
  // to 0 by those reset events, not by an ordinary push).
  ctrCycleCounter_ = 0;
  ctrCcv_ = true;
}


template <typename URV>
void
CsRegs<URV>::ctrPopReturn()
{
  // smctr.adoc L692/L692b: decrement WRPTR FIRST, then invalidate the entry WRPTR now
  // points at. Before the decrement, WRPTR names the NEXT entry to be written, so the
  // most-recently-written entry (logical entry 0) lives at physical index (WRPTR-1) mod
  // depth -- exactly the ctrEntryPhysIndex(sel=0x200) formula, Y = (WRPTR - X - 1) mod
  // depth with X=0. Decrementing WRPTR to WRPTR-1 makes the new WRPTR value itself equal
  // to that same physical index, so "decrement then invalidate at the new WRPTR value" and
  // "invalidate logical entry 0 then decrement" name the identical physical slot -- but
  // only the decrement-first order also leaves WRPTR correctly positioned for a subsequent
  // ctrEntryPhysIndex() call to see logical entry 0 as what was previously logical entry 1
  // (spec: "entry 0 is invalidated and moves to logical entry depth-1, while logical
  // entries 1..depth-1 move to 0..depth-2"), which is what makes decrement-first the
  // correct sequencing rather than merely an equivalent one.
  decrementCtrWrptr();

  auto csr = findCsr(CsrNumber::SCTRSTATUS);
  if (not csr)
    return;

  unsigned wrptr = unsigned(csr->read()) & 0xff;
  unsigned y = wrptr & ctrWrptrMask();

  // Only the valid bit (ctrsource.V) is cleared -- source/target/type/ccv/cc are left as
  // whatever they were. Unlike SCTRCLR (clearCtrEntries), RASEMU pop does not zero the
  // entry's other fields; the spec only says "invalidating... by setting ctrsource.V=0".
  ctrEntries_.at(y).valid = false;
}


template <typename URV>
void
CsRegs<URV>::ctrOverwriteEntry0(uint64_t source, uint64_t target, unsigned type)
{
  // smctr.adoc L693: co-routine swap overwrites logical entry 0's content in place without
  // moving WRPTR. Reuse the same logical-index-0 -> physical-index formula ctrEntryPhysIndex
  // already implements (sel=0x200 => X=0) rather than re-deriving it by hand.
  unsigned y = 0;
  if (not ctrEntryPhysIndex(0x200, y))
    return;  // Defensive: logical entry 0 always exists for any depth >= 1.

  // This is a genuine new record (the spec frames the "call" half of a co-routine swap as
  // conceptually a push), so it gets the identical real cycle-count encoding ctrPushEntry
  // uses -- CC/CCV are not skipped just because this path does not call ctrPushEntry.
  //
  // ctrOverwriteEntry0 is reached only from the RASEMU branch (xctrctl.RASEMU=1, type==12
  // co-routine swap), so it is unconditionally a RAS-emulation "call" in the same sense
  // ctrPushEntry's rasemuCall parameter identifies: smctr.adoc L722-723 notes a RAS-
  // emulation pop/overwrite would need to add the replaced entry's CC back into
  // CtrCycleCounter to stay meaningful, and sanctions recording CCV=0 for all such calls
  // instead -- applied here identically to the plain-call case in ctrPushEntry.
  bool ccv = false;
  uint16_t cc = encodeCtrCycleCount(ctrCycleCounter_);

  ctrEntries_.at(y) = CtrEntry{true, source, target, /*misp=*/false, type, ccv, cc};

  // Same post-record bookkeeping as ctrPushEntry: start a new inter-record interval.
  ctrCycleCounter_ = 0;
  ctrCcv_ = true;
}


template <typename URV>
bool
CsRegs<URV>::ctrEntryPhysIndex(uint64_t sel, unsigned& phys) const
{
  auto x = unsigned(sel - 0x200);
  if (x >= ctrDepth_)
    return false;

  URV status = peek(CsrNumber::SCTRSTATUS);
  unsigned wrptr = unsigned(status) & 0xff;
  unsigned mask = ctrWrptrMask();
  phys = (wrptr - x - 1) & mask;
  return true;
}


template <typename URV>
bool
CsRegs<URV>::readCtrSource(uint64_t sel, URV& value) const
{
  value = 0;
  unsigned y = 0;
  if (not ctrEntryPhysIndex(sel, y))
    return true;

  const auto& entry = ctrEntries_.at(y);
  value = URV(entry.source) & ~URV(1);
  if (entry.valid)
    value |= 1;
  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeCtrSource(uint64_t sel, URV value)
{
  unsigned y = 0;
  if (not ctrEntryPhysIndex(sel, y))
    return true;  // Logical entry does not exist at the current depth: ignore the write.

  auto& entry = ctrEntries_.at(y);
  entry.valid = (value & 1) != 0;
  entry.source = uint64_t(value) & ~uint64_t(1);
  return true;
}


template <typename URV>
bool
CsRegs<URV>::readCtrTarget(uint64_t sel, URV& value) const
{
  value = 0;
  unsigned y = 0;
  if (not ctrEntryPhysIndex(sel, y))
    return true;

  const auto& entry = ctrEntries_.at(y);
  value = URV(entry.target) & ~URV(1);  // MISP (bit 0) is unimplemented: always read as 0.
  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeCtrTarget(uint64_t sel, URV value)
{
  unsigned y = 0;
  if (not ctrEntryPhysIndex(sel, y))
    return true;  // Logical entry does not exist at the current depth: ignore the write.

  auto& entry = ctrEntries_.at(y);
  entry.target = uint64_t(value) & ~uint64_t(1);  // MISP (bit 0) is read-only 0: ignore it.
  return true;
}


template <typename URV>
bool
CsRegs<URV>::readCtrData(uint64_t sel, URV& value) const
{
  value = 0;
  unsigned y = 0;
  if (not ctrEntryPhysIndex(sel, y))
    return true;

  const auto& entry = ctrEntries_.at(y);
  value = URV(entry.type & 0xf);
  if (entry.ccv)
    value |= URV(1) << 15;
  value |= URV(entry.cc) << 16;
  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeCtrData(uint64_t sel, URV value)
{
  unsigned y = 0;
  if (not ctrEntryPhysIndex(sel, y))
    return true;  // Logical entry does not exist at the current depth: ignore the write.

  auto& entry = ctrEntries_.at(y);
  entry.type = unsigned(value) & 0xf;
  entry.ccv = ((value >> 15) & 1) != 0;
  // smctr.adoc L654-659: CC is CCE[14:12] + CCM[11:0] -- only 15 bits wide. This build
  // implements a 3-bit CCE (encodeCtrCycleCount's CceBits), occupying exactly that
  // 15-bit span; cc bit 15 (ctrdata bit 31) is an unimplemented 4th CCE bit and must be
  // read-only 0 per "Unimplemented CCE bits are read-only 0", so mask it off here rather
  // than storing the raw software-supplied 16-bit field verbatim.
  entry.cc = uint16_t((value >> 16) & 0x7fffu);
  return true;
}


template <typename URV>
void
CsRegs<URV>::enableZicntr(bool flag)
{
  using CN = CsrNumber;
  for (auto csrn: { CN::CYCLE, CN::TIME, CN::INSTRET })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(flag);
    }
  if (rv32_)
    for (auto csrn: { CN::CYCLEH, CN::TIMEH, CN::INSTRETH })
      {
	auto csr = findCsr(csrn);
	csr->setImplemented(flag);
      }

  // Make IR/TM/CY bits read only zero in MCOUNTEREN/SCOUNTEREN/HCOUNTEREN if the
  // RETIRED/TIME/CYCLE CSRs are not implemented. This is not explicitly stated in the
  // spec but it is in the lore.
  URV mask = 7;  // Least sig 3 bits of MCOUNTEREN.
  auto& mce = regs_.at(unsigned(CN::MCOUNTEREN));
  auto& sce = regs_.at(unsigned(CN::SCOUNTEREN));
  auto& hce = regs_.at(unsigned(CN::HCOUNTEREN));

  if (flag)
    {
      mce.setReadMask(mce.getReadMask() | mask);
      sce.setReadMask(sce.getReadMask() | mask);
      hce.setReadMask(hce.getReadMask() | mask);
    }

  zicntrOn_ = flag;
}


template <typename URV>
void
CsRegs<URV>::enableZihpm(bool flag)
{
  using CN = CsrNumber;

  for (unsigned i = 3; i <= 31; ++i)
    {
      auto csrn = advance(CN::HPMCOUNTER3, i - 3);
      auto csr = findCsr(csrn);
      csr->setImplemented(flag);
      if (rv32_)
        {
          auto csrnh = advance(CN::HPMCOUNTER3H, i - 3);
          auto csrh = findCsr(csrnh);
          csrh->setImplemented(flag);
        }
    }

  // If zihmp is disabled make bits corresponding to counters read only zero in
  // MCOUNTEREN/SCOUNTEREN/HCOUNTEREN.
  auto& mce = regs_.at(unsigned(CN::MCOUNTEREN));
  auto& sce = regs_.at(unsigned(CN::SCOUNTEREN));
  auto& hce = regs_.at(unsigned(CN::HCOUNTEREN));
  URV mask = (~URV(0)) << 3;
  if (flag)
    {
      mce.setReadMask(mce.getReadMask() | mask);
      sce.setReadMask(sce.getReadMask() | mask);
      hce.setReadMask(hce.getReadMask() | mask);
    }
  else
    {
      mce.setReadMask(mce.getReadMask() & ~mask);
      sce.setReadMask(sce.getReadMask() & ~mask);
      hce.setReadMask(hce.getReadMask() & ~mask);
    }

  zihpmOn_ = flag;
}


template <typename URV>
void
CsRegs<URV>::enableSmstateen(bool flag)
{
  using CN = CsrNumber;

  stateenOn_ = flag;

  auto enableCsr = [this] (CN csrn, bool flag) {
    auto csr = findCsr(csrn);
    if (csr)
      csr->setImplemented(flag);
  };

  for (auto csrn : { CN::MSTATEEN0, CN::MSTATEEN1, CN::MSTATEEN2, CN::MSTATEEN3 } )
    enableCsr(csrn, flag);

  if (rv32_)
    for (auto csrn : { CN::MSTATEEN0H, CN::MSTATEEN1H, CN::MSTATEEN2H, CN::MSTATEEN3H } )
      enableCsr(csrn, flag);

  flag &= superEnabled_;
  for (auto csrn : { CN::SSTATEEN0, CN::SSTATEEN1, CN::SSTATEEN2, CN::SSTATEEN3 } )
    enableCsr(csrn, flag);

  flag &= hyperEnabled_;
  for (auto csrn : { CN::HSTATEEN0, CN::HSTATEEN1, CN::HSTATEEN2, CN::HSTATEEN3 } )
    enableCsr(csrn, flag);

  if (rv32_)
    for (auto csrn : { CN::HSTATEEN0H, CN::HSTATEEN1H, CN::HSTATEEN2H, CN::HSTATEEN3H } )
      enableCsr(csrn, flag);
}


template <typename URV>
void
CsRegs<URV>::updateStateenMasks()
{
  using CN = CsrNumber;

  // Bits of MSTATEEN0/HSTATEEN0 that control state of other extensions are writable
  // only if the hart implements that state; otherwise they are read-only zero.
  Mstateen0Fields managed, mbits;
  managed.bits_.ACLIC = managed.bits_.CTR = managed.bits_.SRMCFG = managed.bits_.P1P13 = 1;
  managed.bits_.CONTEXT = managed.bits_.IMSIC = managed.bits_.AIA = managed.bits_.CSRIND = 1;
  managed.bits_.ENVCFG = 1;

  auto implemented = [this] (CN csrn) {
    auto csr = findCsr(csrn);
    return csr and csr->isImplemented();
  };

  if (superEnabled_)
    {
      mbits.bits_.ACLIC = aclic_ or implemented(CN::SSPCS) or implemented(CN::SIJT);
      mbits.bits_.SRMCFG = ssqosidOn_;
      mbits.bits_.P1P13 = rv32_ and hyperEnabled_;  // HEDELEGH exists only in RV32.
      // CONTEXT controls scontext and hcontext (Priv §6.1.2), not Sdtrig or mcontext.
      mbits.bits_.CONTEXT = (implemented(CN::SCONTEXT) or implemented(CN::MSCONTEXT)
                             or implemented(CN::HCONTEXT));
      mbits.bits_.IMSIC = aiaEnabled_ and imsic_;  // Read-only zero without an IMSIC.
      mbits.bits_.AIA = aiaEnabled_;
      mbits.bits_.CSRIND = aiaEnabled_ or sscsrindOn_;
      // Smctr/Ssctr: gates S/VS-mode-visible CTR state. Either extension alone makes the
      // S-level CTR CSRs implemented (CsRegs::updateCtrImplemented), so either alone must
      // also be able to light up mstateen0.CTR -- not just ssctrOn_.
      mbits.bits_.CTR = smctrOn_ or ssctrOn_;
      mbits.bits_.ENVCFG = 1;
    }

  // SRMCFG and P1P13 are reserved in HSTATEEN0.
  Mstateen0Fields hbits(mbits.value_);
  hbits.bits_.SRMCFG = hbits.bits_.P1P13 = 0;
  // hstateen0.CONTEXT controls scontext (mscontext is the scontext alias).
  hbits.bits_.CONTEXT = implemented(CN::SCONTEXT) or implemented(CN::MSCONTEXT);

  auto update = [this] (CN csrn, URV mng, URV bits) {
    auto csr = findCsr(csrn);
    if (not csr)
      return;
    csr->setWriteMask((csr->getWriteMask() & ~mng) | bits);
    csr->poke(csr->value() & ~(mng & ~bits));  // Clear bits now read-only-zero.
  };

  if (rv32_)
    {
      update(CN::MSTATEEN0H, managed.value_ >> 32, mbits.value_ >> 32);
      update(CN::HSTATEEN0H, managed.value_ >> 32, hbits.value_ >> 32);
    }
  else
    {
      update(CN::MSTATEEN0, managed.value_, mbits.value_);
      update(CN::HSTATEEN0, managed.value_, hbits.value_);
    }

  // Bit 63 (SE) of mstateen1-3 may be read-only zero only if the hypervisor extension is
  // not implemented; otherwise, it must be writeable. Without H, the configured mask is
  // kept. Bit 63 of each hstateen is always writable.
  URV se = URV(1) << (8*sizeof(URV) - 1);  // Bit 63 (bit 31 of high CSR in rv32).
  for (unsigned ix = 1; ix <= 3; ++ix)
    {
      if (hyperEnabled_)
        update(advance(rv32_ ? CN::MSTATEEN0H : CN::MSTATEEN0, ix), se, se);

      CN hnum = advance(rv32_ ? CN::HSTATEEN0H : CN::HSTATEEN0, ix);
      update(hnum, se, se);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSsqosid(bool flag)
{
  ssqosidOn_ = flag;
  auto csr = findCsr(CsrNumber::SRMCFG);
  if (csr)
    csr->setImplemented(flag);
}


template <typename URV>
void
CsRegs<URV>::enableSmrnmi(bool flag)
{
  using CN = CsrNumber; 
  for (auto csrn : { CN::MNSCRATCH, CN::MNEPC, CN::MNCAUSE, CN::MNSTATUS })
    {
      auto csr = findCsr(csrn);
      if (not csr)
	assert(0 && "Error: Undefined CSR in SMRNMI extension");
      else
	csr->setImplemented(flag);
    }
}


template <typename URV>
void
CsRegs<URV>::enableVector(bool flag)
{
  for (auto csrn : { CsrNumber::VSTART, CsrNumber::VXSAT, CsrNumber::VXRM,
		     CsrNumber::VCSR, CsrNumber::VL, CsrNumber::VTYPE,
		     CsrNumber::VLENB } )
    {
      auto csr = findCsr(csrn);
      if (not csr)
        {
          std::cerr << "Error: CsRegs::enableVector: CSR number 0x"
                    << std::hex << URV(csrn) << std::dec << " undefined\n";
          assert(0 && "Error: Assertion failed");
        }
      else
        csr->setImplemented(flag);
    }
}


template <typename URV>
void
CsRegs<URV>::enableAia(bool flag)
{
  using enum CsrNumber;

  aiaEnabled_ = flag;

  // Smcsrind owns machine indirect CSR access independently of Smaia.
  // If Smaia is enabled, make these CSRS implemented.
  // Even if Smaia is disabled, these CSRs are implemented if Smcsrind is enabled.
  auto smcsrindFlag = flag or smcsrindOn_;
  for (auto csrn : { MISELECT, MIREG, MIREG2, MIREG3, MIREG4, MIREG5, MIREG6 })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(smcsrindFlag);
    }

  // Sscsrind owns supervisor indirect CSR access independently of Smaia.
  // If Smaia is enabled, make these CSRS implemented.
  // Even if Smaia is disabled, these CSRs are implemented if Sscsrind is enabled.
  // Supervisor CSRs do not exist without supervisor mode.
  auto sscsrindFlag = (flag or sscsrindOn_) and superEnabled_;
  for (auto csrn : { SISELECT, SIREG, SIREG2, SIREG3, SIREG4, SIREG5, SIREG6 })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(sscsrindFlag);
    }

  for (auto csrn : { MTOPEI, MTOPI })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(flag);
    }

  // MVIEN/MVIP and the supervisor AIA CSRs do not exist without supervisor mode.
  bool sflag = superEnabled_ and flag;
  for (auto csrn : { MVIEN, MVIP, STOPEI, STOPI })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(sflag);
    }

  bool hflag = hyperEnabled_ and flag;
  for (auto csrn : { HVIEN, HVICTL, HVIPRIO1, HVIPRIO2, VSTOPEI, VSTOPI })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(hflag);
    }

  // Sscsrind owns hypervisor indirect CSR access independently of Smaia.
  // If Smaia is enabled, make these CSRS implemented.
  // Even if Smaia is disabled, these CSRs are implemented if Sscsrind & hypervisor is
  // enabled.
  auto hflag2 = hflag or (sscsrindOn_ and hyperEnabled_);
  for (auto csrn : { VSISELECT, VSIREG, VSIREG2, VSIREG3, VSIREG4, VSIREG5, VSIREG6 })
    {
      auto csr = findCsr(csrn);
      csr->setImplemented(hflag2);
    }

  if (sizeof(URV) == 4)
    {
      for (auto csrn : { MIEH, MIPH })
	{
	  auto csr = findCsr(csrn);
	  csr->setImplemented(flag);
	}

      for (auto csrn : { MIDELEGH, MVIENH, MVIPH, SIEH, SIPH })
	{
	  auto csr = findCsr(csrn);
	  csr->setImplemented(sflag);
	}

      for (auto csrn : { HIDELEGH, HVIENH, HVIPH, HVIPRIO1H, HVIPRIO2H, VSIEH, VSIPH } )
	{
	  auto csr = findCsr(csrn);
	  csr->setImplemented(hflag);
	}
    }

  updateLcofMask();
  updateHidelegMasks();
}


template <typename URV>
void
CsRegs<URV>::enableSmmpm(bool flag)
{
  using CN = CsrNumber;

  smmpmOn_ = flag;
  updateMseccfg();

  if constexpr (sizeof(URV) == 8)
    {
      uint8_t mask = flag? 0x3 : 0;
      MseccfgFields<URV> rm{regs_.at(size_t(CN::MSECCFG)).getReadMask()};
      rm.bits_.PMM = mask;
      regs_.at(size_t(CN::MSECCFG)).setReadMask(rm.value_);

      setCsrFields(CN::MSECCFG,
                   { {"MML", 1}, {"MMWP", 1}, {"RLB", 1}, {"zero", 5}, {"USEED", 1},
                     {"SSEED", 1}, {"MLPE", 1}, {"ZERO", 21}, {"PMM", 2}, {"zero", 20} });
    }
}


template <typename URV>
void
CsRegs<URV>::enableSsnpm(bool flag)
{
  using CN = CsrNumber;

  if (not rv32_)
    {
      uint8_t mask = flag? 0x3 : 0;
      SenvcfgFields<uint64_t> sf{regs_.at(size_t(CN::SENVCFG)).getReadMask()};
      sf.bits_.PMM = mask;
      regs_.at(size_t(CN::SENVCFG)).setReadMask(sf.value_);

      HenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::HENVCFG)).getReadMask()};
      hf.bits_.PMM = mask;
      regs_.at(size_t(CN::HENVCFG)).setReadMask(hf.value_);

      // Make HSTATUS.HUPMM read-only-zero or writable.
      auto& hstatus = regs_.at(size_t(CN::HSTATUS));

      HstatusFields<uint64_t> hsf{hstatus.getReadMask()};
      hsf.bits_.HUPMM = mask;
      hstatus.setReadMask(hsf.value_);

      hsf.value_ = hstatus.getWriteMask();
      hsf.bits_.HUPMM = mask;
      hstatus.setWriteMask(hsf.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSmnpm(bool flag)
{
  using CN = CsrNumber;

  if (not rv32_)
    {
      MenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::MENVCFG)).getReadMask()};
      uint8_t mask = flag? 0x3 : 0;
      hf.bits_.PMM = mask;
      regs_.at(size_t(CN::MENVCFG)).setReadMask(hf.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableZkr(bool flag)
{
  using CN = CsrNumber;

  auto csr = findCsr(CN::SEED);
  if (not csr)
    {
      std::cerr << "Error: enableZkr: CSR number 0x"
		<< std::hex << URV(CN::SEED) << std::dec << " is not defined\n";
      assert(0 && "Error: Assertion failed");
    }
  else
    csr->setImplemented(flag);

  MseccfgFields<URV> mf{regs_.at(size_t(CN::MSECCFG)).getReadMask()};
  mf.bits_.USEED = flag and userEnabled_;
  mf.bits_.SSEED = flag and superEnabled_;
  regs_.at(size_t(CN::MSECCFG)).setReadMask(mf.value_);

  zkrOn_ = flag;
  updateMseccfg();
}


template <typename URV>
void
CsRegs<URV>::updateMseccfg()
{
  using CN = CsrNumber;

  // MSECCFG exists if any extension that adds a field to it is implemented. Otherwise,
  // it is reserved.
  bool exists = smepmpOn_ or zkrOn_ or zicfilpOn_ or smmpmOn_;
  regs_.at(size_t(CN::MSECCFG)).setImplemented(exists);
  if (rv32_)
    regs_.at(size_t(CN::MSECCFGH)).setImplemented(exists);
}


template <typename URV>
void
CsRegs<URV>::enableSmepmp(bool flag)
{
  using CN = CsrNumber;

  // Make bits corresponding to Smepmp readbale in MSECCFG if flag is true and
  // read-only-zero otherwise.
  MseccfgFields<URV> mf{regs_.at(size_t(CN::MSECCFG)).getReadMask()};
  mf.bits_.MML = flag;
  mf.bits_.MMWP = flag;
  mf.bits_.RLB = flag;
  regs_.at(size_t(CN::MSECCFG)).setReadMask(mf.value_);

  smepmpOn_ = flag;
  updateMseccfg();
}


template <typename URV>
void
CsRegs<URV>::enableZicfilp(bool flag)
{
  using CN = CsrNumber;

  // Update SPELP writability in MSTATUS
  auto& mstatus = regs_.at(size_t(CN::MSTATUS));
  MstatusFields<URV> mfields{mstatus.getWriteMask()};
  mfields.bits_.SPELP = flag;
  mstatus.setWriteMask(mfields.value_);

  // MPELP is bit 9 of MSTATUSH in RV32, bit 41 of MSTATUS in RV64.
  if constexpr (sizeof(URV) == 4)
    {
      auto& msh = regs_.at(size_t(CN::MSTATUSH));
      auto mpelp = URV(1) << 9;
      if (not flag)
        msh.write(msh.read() & ~mpelp);
      auto mask = msh.getWriteMask();
      msh.setWriteMask(flag ? (mask | mpelp) : (mask & ~mpelp));
    }
  else if constexpr (sizeof(URV) == 8)
    {
      auto mpelp = URV(1) << 41;
      if (not flag)
        mstatus.write(mstatus.read() & ~mpelp);
      auto mask = mstatus.getWriteMask();
      mstatus.setWriteMask(flag ? (mask | mpelp) : (mask & ~mpelp));
    }

  // Update SPELP readable/writable in SSTATUS.
  auto& sstatus = regs_.at(size_t(CN::SSTATUS));
  MstatusFields<URV> sfields{sstatus.getWriteMask()};
  sfields.bits_.SPELP = flag;
  sstatus.setWriteMask(sfields.value_);

  sfields.value_ = sstatus.getReadMask();
  sfields.bits_.SPELP = flag;
  sstatus.setReadMask(sfields.value_);

  auto& vsstatus = regs_.at(size_t(CN::VSSTATUS));
  MstatusFields<URV> vsf{vsstatus.getWriteMask()};
  vsf.bits_.SPELP = flag;
  vsstatus.setWriteMask(vsf.value_);

  MseccfgFields<URV> mf{regs_.at(size_t(CN::MSECCFG)).getReadMask()};
  mf.bits_.MLPE = flag;
  regs_.at(size_t(CN::MSECCFG)).setReadMask(mf.value_);
  zicfilpOn_ = flag;
  updateMseccfg();

  MenvcfgFields<URV> env{regs_.at(size_t(CN::MENVCFG)).getReadMask()};
  env.bits_.LPE = flag;
  regs_.at(size_t(CN::MENVCFG)).setReadMask(env.value_);

  env = regs_.at(size_t(CN::SENVCFG)).getReadMask();
  env.bits_.LPE = flag;
  regs_.at(size_t(CN::SENVCFG)).setReadMask(env.value_);

  env = regs_.at(size_t(CN::HENVCFG)).getReadMask();
  env.bits_.LPE = flag;
  regs_.at(size_t(CN::HENVCFG)).setReadMask(env.value_);
}


template <typename URV>
void
CsRegs<URV>::enableZicfiss(bool flag)
{
  using CN = CsrNumber;

  MenvcfgFields<URV> env{regs_.at(size_t(CN::MENVCFG)).getReadMask()};
  env.bits_.SSE = flag;
  regs_.at(size_t(CN::MENVCFG)).setReadMask(env.value_);

  env = regs_.at(size_t(CN::SENVCFG)).getReadMask();
  env.bits_.SSE = flag;
  regs_.at(size_t(CN::SENVCFG)).setReadMask(env.value_);

  env = regs_.at(size_t(CN::HENVCFG)).getReadMask();
  env.bits_.SSE = flag;
  regs_.at(size_t(CN::HENVCFG)).setReadMask(env.value_);

  auto csr = findCsr(CsrNumber::SSP);
  if (csr)
    csr->setImplemented(flag);

  updateSsp();
}


template <typename URV>
void
CsRegs<URV>::enableSmnip(bool flag)
{
  using CN = CsrNumber;
  for (auto csrn : { CN::MISTATUS, CN::MITHRESHOLD, CN::MTOPSI } )
    {
      auto csr = findCsr(csrn);
      if (csr)
        csr->setImplemented(flag);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSsnip(bool flag)
{
  using CN = CsrNumber;
  for (auto csrn : { CN::SISTATUS, CN::SITHRESHOLD, CN::STOPSI } )
    {
      auto csr = findCsr(csrn);
      if (csr)
        csr->setImplemented(flag);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSmcsps(bool flag)
{
  using CN = CsrNumber;

  auto csr = findCsr(CN::MSPCS);
  if (csr)
    csr->setImplemented(flag);
}


template <typename URV>
void
CsRegs<URV>::enableSscsps(bool flag)
{
  using CN = CsrNumber;

  auto csr = findCsr(CN::SSPCS);
  if (csr)
    csr->setImplemented(flag);
}


template <typename URV>
void
CsRegs<URV>::enableSmijt(bool flag)
{
  regs_.at(size_t(CsrNumber::MIJT)).setImplemented(flag);
}


template <typename URV>
void
CsRegs<URV>::enableSsijt(bool flag)
{
  regs_.at(size_t(CsrNumber::SIJT)).setImplemented(flag);
}


template <typename URV>
bool
CsRegs<URV>::isPrivilegeModeSupported(PrivilegeMode pm) const
{
  using PM = PrivilegeMode;

  if (pm == PM::Reserved)
    return false;
  if (pm == PM::Supervisor and not superEnabled_)
    return false;
  if (pm == PM::User and not userEnabled_)
    return false;
  return true;
}


template <typename URV>
PrivilegeMode
CsRegs<URV>::lowestPrivilegeMode() const
{
  using PM = PrivilegeMode;
  return userEnabled_ ? PM::User : (superEnabled_ ? PM::Supervisor : PM::Machine);
}


template <typename URV>
PrivilegeMode
CsRegs<URV>::legalizePrivilegeMode(PrivilegeMode requested,
                                   PrivilegeMode previous) const
{
  if (isPrivilegeModeSupported(requested))
    return requested;

  if (mapIllegalPrivilegeToLowest_)
    return lowestPrivilegeMode();

  if (isPrivilegeModeSupported(previous))
    return previous;

  return lowestPrivilegeMode();
}


template <typename URV>
URV
CsRegs<URV>::legalizeMstatus(URV value) const
{
  MstatusFields<URV> fields(value);
  auto mpp = PrivilegeMode(fields.bits_.MPP);
  auto spp = PrivilegeMode(fields.bits_.SPP);

  if (fields.bits_.FS == unsigned(FpStatus::Dirty) or
      fields.bits_.XS == unsigned(FpStatus::Dirty) or
      fields.bits_.VS == unsigned(VecStatus::Dirty) or
      fields.bits_.MS == unsigned(VecStatus::Dirty))
    fields.bits_.SD = 1;
  else
    fields.bits_.SD = 0;

  assert(spp == PrivilegeMode(0) or spp == PrivilegeMode(1));

  if (not superEnabled_)
    spp = PrivilegeMode(0);

  // Fields of S-mode and U-mode are read-only zero while those modes are disabled (e.g.
  // by clearing misa.S or misa.U), as on a hart without them (see setDefaultMasks).
  if (not superEnabled_)
    {
      fields.bits_.SIE = fields.bits_.SPIE = 0;
      fields.bits_.SUM = fields.bits_.MXR = fields.bits_.TVM = fields.bits_.TSR = 0;
    }
  if (not userEnabled_)
    fields.bits_.MPRV = 0;
  if (not superEnabled_ and not userEnabled_)
    fields.bits_.TW = 0;

  auto prevMpp = PrivilegeMode(MstatusFields<URV>{peekMstatus()}.bits_.MPP);
  mpp = legalizePrivilegeMode(mpp, prevMpp);

  fields.bits_.MPP = unsigned(mpp);
  fields.bits_.SPP = unsigned(spp);

  if constexpr (sizeof(URV) == 8)
    {
      // SXL/UXL are read-only zero if S/U is not implemented.
      fields.bits_.SXL = superEnabled_ ? 2 : 0;
      fields.bits_.UXL = userEnabled_ ? 2 : 0;
    }

  return fields.value_;
}


template <typename URV>
URV
legalizeMisa(Csr<URV>* csr, URV v)
{
  URV wm = csr->getWriteMask();
  if (wm == 0)
    return csr->getResetValue();

  v = (v & wm) | (csr->read() & ~wm) ;

  // E must be complement of I
  bool i = v & (1 << ('I' - 'A'));
  bool e = v & (1 << ('E' - 'A'));
  if (e == i)
    v ^= v & (1 << ('E' - 'A'));  // Flip E bit.
      
  if ((v & (1 << ('F' - 'A'))) == 0)
    v &= ~(URV(1) << ('D' - 'A'));  // D is off if F is off.

  if ((v & (1 << ('F' - 'A'))) == 0 or (v & (1 << ('D' - 'A'))) == 0)
    v &= ~(URV(1) << ('V' - 'A'));  // V is off if F or D is off.

  if ((v & (1 << ('U' - 'A'))) == 0)
    v &= ~(URV(1) << ('S' - 'A')); // S is off if U is off.

  if ((v & (1 << ('S' - 'A'))) == 0)
    v &= ~(URV(1) << ('H' - 'A')); // H is off if S is off.

  return v;
}


template <typename URV>
bool
CsRegs<URV>::writeSip(URV value, bool recordWr)
{
  using CN = CsrNumber;

  Csr<URV>* sip = getImplementedCsr(CN::SIP);
  if (not sip)
    return false;

  URV prevSipMask = sip->getWriteMask();
  URV sipMask = prevSipMask;

  auto mip = getImplementedCsr(CN::MIP);
  if (mip)
    sipMask &= mip->getWriteMask(); // In case SIP mask is more permissive than MIP.

  auto mideleg = getImplementedCsr(CN::MIDELEG);
  sipMask &= mideleg ? mideleg->read() : 0; // Only delegated bits writeable

  // Bits SGEIP, VSEIP, VSTIP, VSSIP are not writeable in SIE/SIP.
  sipMask &= ~ URV(0x1444);

  // Bits 5 and 9 are not writable in SIP either (even when filtering is on).
  sipMask &= ~URV(0x220);

  // Where mideleg is 0 and mvien is 1, SIP becomes an alias to mvip. More
  // importantly, mvip is a separate writable bit.
  // See AIA spec section 5.3.
  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  auto mvip = getImplementedCsr(CsrNumber::MVIP);
  if (mideleg and mvien and mvip)
    {
      // Bits 5 and 9 are not writable in SIP even when aliased to MVIP.
      URV mvipMask = mvien->read() & ~mideleg->read() & ~URV(0x220);
      sipMask &= ~ mvipMask;  // Don't write SIP where SIP is an alias to MVIP
      mvip->write((mvip->read() & ~mvipMask) | (value & mvipMask)); // Write MVIP instead.

#if 0
      // If MIDELEG[1] is set then SIP[1] aliases MIP[1] and if MVIEN[1] is clear then
      // then MIP[1] aliases MVIP[1].
      mvipMask = ~mvien->read() & mideleg->read() & URV(0x2);
      mvip->write((mvip->read() & ~mvipMask) | (value & mvipMask));
#endif

      if (recordWr)
        recordWrite(CN::MVIP);
    }

  sip->setWriteMask(sipMask);
  sip->write(value);
  sip->setWriteMask(prevSipMask);

  if (recordWr)
    recordWrite(CN::SIP);

  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeSie(URV value, bool recordWr)
{
  using CN = CsrNumber;

  Csr<URV>* sie = getImplementedCsr(CN::SIE);
  if (not sie)
    return false;

  URV prevSieMask = sie->getWriteMask();
  URV sieMask = prevSieMask;

  auto mie = getImplementedCsr(CN::MIE);
  if (mie)
    sieMask &= mie->getWriteMask(); // In case SIE mask is more permissive than MIE.

  auto mideleg = getImplementedCsr(CN::MIDELEG);
  sieMask &= mideleg ? mideleg->read() : 0; // Only delegated bits writeable

  // Bits SGEIP, VSEIP, VSTIP, VSSIP are not writeable in SIE/SIP.
  sieMask &= ~ URV(0x1444);

  // Where mideleg is 0 and mvien is 1, SIE becomes writable independent of MIP.
  // See AIA spec section 5.3.
  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  auto mvip = getImplementedCsr(CsrNumber::MVIP);  // Why do we need MVIP?
  if (mideleg and mvien and mvip)
    {
      URV smask = mvien->read() & ~mideleg->read();
      sieMask &= ~ smask;  // Don't write SIE where SIE is indepedent of MIE

      // Write shadow sie instead.
      shadowSie_ = (shadowSie_ & ~smask) | (value &  smask);
    }

  sie->setWriteMask(sieMask);
  sie->write(value);
  sie->setWriteMask(prevSieMask);

  if (recordWr)
    recordWrite(CN::SIE);

  // When hideleg is 1, SIE becomes an alias of vsie for bits 13-63. See
  // AIA section 6.3.2.
  auto hideleg = getImplementedCsr(CsrNumber::HIDELEG);
  auto vsie = getImplementedCsr(CsrNumber::VSIE);
  if (hideleg and vsie)
    {
      URV mask = hideleg->read() & ~URV(0x1fff);
      if (mask)
        {
          vsie->write((vsie->read() & ~mask) | ((sie->read() | shadowSie_) & mask));
          if (recordWr)
            recordWrite(CN::VSIE);
        }
    }

  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeSstateen(CsrNumber num, URV value, bool record)
{
  using CN = CsrNumber;

  if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    {
      CN base = CN::SSTATEEN0;
      unsigned ix = unsigned(num) - unsigned(base);

      auto csr = getImplementedCsr(num, virtMode_);
      if (not csr)
	return false;

      URV prevMask = csr->getWriteMask();
      URV mask = prevMask;

      CN mnum = advance(CN::MSTATEEN0, ix);
      auto mcsr = getImplementedCsr(mnum);
      if (mcsr)
	mask &= mcsr->read();

      if (virtMode_)
	{
	  CN hnum = advance(CN::HSTATEEN0, ix);
	  auto hcsr = getImplementedCsr(hnum);
	  if (hcsr)
	    mask &= hcsr->read();
	}

      csr->setWriteMask(mask);
      csr->write(value);
      csr->setWriteMask(prevMask);
      if (record)
        recordWrite(num);
      return true;
    }

  return false;
}


template <typename URV>
bool
CsRegs<URV>::writeHstateen(CsrNumber num, URV value, bool record)
{
  using CN = CsrNumber;

  if ((num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3) or
      (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H))

    {
      CN base = CN::HSTATEEN0;
      if (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H)
	base = CN::HSTATEEN0H;
      unsigned ix = unsigned(num) - unsigned(base);

      auto csr = getImplementedCsr(num, virtMode_);
      if (not csr)
	return false;

      URV prevMask = csr->getWriteMask();
      URV mask = prevMask;

      CN mnum = CN::MSTATEEN0;
      if (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H)
        mnum = CN::MSTATEEN0H;
      mnum = advance(mnum, ix);
      auto mcsr = getImplementedCsr(mnum);
      if (mcsr)
	mask &= mcsr->read();

      csr->setWriteMask(mask);
      csr->write(value);
      csr->setWriteMask(prevMask);
      if (record)
        recordWrite(num);
      return true;
    }

  return false;
}


template <typename URV>
bool
CsRegs<URV>::writeMireg(CsrNumber num, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);

  if (aclic_ and isAclicSelect(sel))
    {
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeMireg(sel, value))
        return false;
      aclic_->readMireg(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (imsic_ and isImsicSelect(sel))
    {
      if (not imsic_->writeMireg(sel, value))
        return false;

      imsic_->readMireg(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (unsigned ix = 0; isPmaSelect(sel, ix))
    {
      // We use the write/poke masks of PMACFG0
      auto pmacfg0 = getImplementedCsr(CsrNumber::PMACFG0);
      if (not pmacfg0)
        return false;

      auto prev = pmacfgVals_.at(ix);
      value = pmaMgr_.legalizePmacfg(prev, value);

      URV mask = pmacfg0->getWriteMask() & pmacfg0->getPokeMask();
      auto next = (value & mask) | (prev & ~mask);

      pmacfgVals_.at(ix) = next;
      if (record)
        recordWrite(num);
      return true;
    }

  if (isIprioArraySelect(sel))
    {
      if (sizeof(URV) == 8 and (sel & 1))
        return false;
      return true;  // Read-only zero array: the write is ignored.
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeMireg2(CsrNumber num, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);

  if (aclic_ and isAclicSelect(sel))
    {
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeMireg2(sel, value))
        return false;
      aclic_->readMireg2(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (unsigned ix = 0; isPmaSelect(sel, ix))
    {
      // We use the write/poke masks of PMAMASK0
      auto pmamask0 = getImplementedCsr(CsrNumber::PMAMASK0);
      if (not pmamask0)
        return false;
      URV mask = pmamask0->getWriteMask() & pmamask0->getPokeMask();
      auto prev = pmamaskVals_.at(ix);
      auto next = (value & mask) | (prev & ~mask);
      pmamaskVals_.at(ix) = next;
      if (record)
        recordWrite(num);
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeMireg3(CsrNumber num, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  if (aclic_ and isAclicSelect(sel))
    {
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeMireg3(sel, value))
        return false;
      aclic_->readMireg3(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeMireg4(CsrNumber num, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode_);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeMireg4(sel, value))
        return false;
      aclic_->readMireg4(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeMireg5(CsrNumber num, URV /*value*/, bool /*record*/)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  if (aclic_ and isAclicSelect(sel))
    return false;

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeMireg6(CsrNumber num, URV /*value*/, bool /*record*/)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::MISELECT);
  if (aclic_ and isAclicSelect(sel))
    return false;

  //  if (unsigned ix = 0; isPmaSelect(sel, ix))
  //    return true;

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeSireg(CsrNumber num, PrivilegeMode /*pm*/, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);

  if (aclic_ and isAclicSelect(sel) and not virtMode)
    {
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeSireg(sel, value))
        return false;
      aclic_->readSireg(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    {
      if (not writeCtrSource(sel, value))
        return false;
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (not imsic_ and isIprioArraySelect(sel))
    return sizeof(URV) != 8 or (sel & 1) == 0;  // Read-only zero: the write is ignored.

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return writeCounterDeleg(num, sel, value, record);

  if (imsic_ and isImsicSelect(sel))
    {
      unsigned guest = 0;
      if (virtMode)
        {
          URV hs = regs_.at(size_t(CsrNumber::HSTATUS)).read();
          HstatusFields<URV> hsf(hs);
          guest = hsf.bits_.VGEIN;
        }

      if (not imsic_->writeSireg(virtMode, guest, sel, value))
        return false;

      imsic_->readSireg(virtMode, guest, sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeSireg2(CsrNumber num, PrivilegeMode /*pm*/, bool virtMode, URV value, bool record)
{
  auto csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);

  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);

      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeSireg2(sel, value))
        return false;

      aclic_->readSireg2(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    {
      if (not writeCtrTarget(sel, value))
        return false;
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return writeCounterDeleg(num, sel, value, record);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeSireg3(CsrNumber num, PrivilegeMode /*pm*/, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);

      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeSireg3(sel, value))
        return false;
      aclic_->readSireg3(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    {
      if (not writeCtrData(sel, value))
        return false;
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (isCounterDelegSelect(sel))
    return writeCounterDeleg(num, sel, value, record);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeSireg4(CsrNumber num, PrivilegeMode /*pm*/, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  if (aclic_ and isAclicSelect(sel))
    {
      assert(not virtMode);
      if (sel >= 0x1000 && sel <= 0x10FF && sizeof(URV) == 8 && (sel & 1))
        return false;  // odd xiselect in RV64 -> illegal instruction
      if (not aclic_->writeSireg4(sel, value))
        return false;
      aclic_->readSireg4(sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // sireg4 is read-only 0 for the CTR entry-register range: ignore the write.

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return writeCounterDeleg(num, sel, value, record);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeSireg5(CsrNumber num, PrivilegeMode /*pm*/, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  if (aclic_ and isAclicSelect(sel))
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // sireg5 is read-only 0 for the CTR entry-register range: ignore the write.

  if (sel >= 0x40 and sel <= 0x42 and not zicntrOn_)
    return false;
  if (sel >= 0x43 and sel <= 0x5f and not zihpmOn_)
    return false;

  if (isCounterDelegSelect(sel))
    return writeCounterDeleg(num, sel, value, record);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeSireg6(CsrNumber num, PrivilegeMode, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::SISELECT);
  if (aclic_ and isAclicSelect(sel))
    return false;

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // sireg6 is read-only 0 for the CTR entry-register range: ignore the write.

  if (isCounterDelegSelect(sel))
    return writeCounterDeleg(num, sel, value, record);

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeVsireg(CsrNumber num, PrivilegeMode, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  unsigned guest = 0;
  URV hs = regs_.at(size_t(CsrNumber::HSTATUS)).read();
  HstatusFields<URV> hsf(hs);
  guest = hsf.bits_.VGEIN;

  auto sel = peek(CsrNumber::VSISELECT);

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    {
      if (not writeCtrSource(sel, value))
        return false;
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  if (imsic_ and isImsicSelect(sel))
    {
      if (not imsic_->writeSireg(true, guest, sel, value))
        return false;

      imsic_->readSireg(true, guest, sel, value);
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeVsireg2(CsrNumber num, PrivilegeMode, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    {
      if (not writeCtrTarget(sel, value))
        return false;
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeVsireg3(CsrNumber num, PrivilegeMode, bool virtMode, URV value, bool record)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    {
      if (not writeCtrData(sel, value))
        return false;
      csr->write(value);
      if (record)
        recordWrite(num);
      return true;
    }

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeVsireg4(CsrNumber num, PrivilegeMode, bool virtMode, URV /*value*/, bool /*rec*/)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // vsireg4 is read-only 0 for the CTR entry-register range: ignore the write.

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeVsireg5(CsrNumber num, PrivilegeMode, bool virtMode, URV /*value*/, bool /*rec*/)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // vsireg5 is read-only 0 for the CTR entry-register range: ignore the write.

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeVsireg6(CsrNumber num, PrivilegeMode, bool virtMode, URV /*value*/, bool /*rec*/)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  auto sel = peek(CsrNumber::VSISELECT);

  if ((smctrOn_ or ssctrOn_) and isCtrEntrySelect(sel))
    return true;  // vsireg6 is read-only 0 for the CTR entry-register range: ignore the write.

  return nopIregOnOobIselect_;  // Success if no-op on out of bound iselect.
}


template <typename URV>
bool
CsRegs<URV>::writeMseccfg(CsrNumber num, URV value, bool recordWr)
{
  Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  value &= csr->getReadMask();   // Avoid writing read-only-zero bits.

  // MML and MMWP remain 1 when set.
  URV prev = csr->read();
  auto pf = MseccfgFields<URV>(prev);   // Previous bit fields
  auto nf = MseccfgFields<URV>(value);  // Next bit fields

  nf.bits_.MML |= pf.bits_.MML;
  nf.bits_.MMWP |= pf.bits_.MMWP;

  // RLB remains 0 if any of the PMPCFG.L is set including in disabled entries.
  bool locked = false;   // True if any PMPCFG is locked.
  for (unsigned i = 0; i < 64; ++i)
    {
      unsigned cfgByte = getPmpConfigByteFromPmpAddr(advance(CsrNumber::PMPADDR0, i));
      if (cfgByte & 0x80)   // Locked bit set
        locked = true;
    }

  if (locked and pf.bits_.RLB == 0)
    nf.bits_.RLB = 0;

  csr->write(nf.value_);

  if (recordWr)
    recordWrite(num);

  return true;
}



template <typename URV>
bool
CsRegs<URV>::writeMtopei(bool record)
{
  if (aclic_)
    {
      // Write to MTOPEI claims the top interrupt: clears its pending bit if possible.
      // Level1/Level0 sources are unaffected (pending is driven by the hardware level).
      // Use ignoreThreshold=true so the claim works regardless of mithreshold.
      unsigned id = aclic_->topInterrupt(true, nullptr, /*ignoreThreshold=*/true);
      if (id)
        aclic_->tryClearPending(/*isMachine=*/true, id);

      if (record)
        recordWrite(CsrNumber::MTOPEI);

      return true;
    }

  if (not imsic_)
    return false;

  // Section 3.9 of AIA: Write to MTOPEI clears the pending bit
  // corresponding to the topid before the write.
  imsic_->claimMachineTop();

  if (record)
    recordWrite(CsrNumber::MTOPEI);

  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeStopei(bool record)
{
  if (aclic_)
    {
      // Write to STOPEI claims the top interrupt: clears its pending bit if possible.
      // Level1/Level0 sources are unaffected (pending is driven by the hardware level).
      // Use ignoreThreshold=true so the claim works regardless of sithreshold.
      unsigned id = aclic_->topInterrupt(false, nullptr, /*ignoreThreshold=*/true);
      if (id)
        aclic_->tryClearPending(/*isMachine=*/false, id);

      if (record)
        recordWrite(CsrNumber::STOPEI);

      return true;
    }

  if (not imsic_)
    return false;

  // Section 3.9 of AIA: Write to STOPEI clears the pending bit
  // corresponding to the topid before the write.
  imsic_->claimSupervisorTop();

  if (record)
    recordWrite(CsrNumber::STOPEI);

  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeVstopei(bool record)
{
  if (not imsic_)
    return false;

  const auto& hs = regs_.at(size_t(CsrNumber::HSTATUS));
  URV hsVal = hs.read();
  HstatusFields<URV> hsf(hsVal);

  unsigned vgein = hsf.bits_.VGEIN;
  if (not vgein or vgein >= imsic_->guestCount())
    return false;

  imsic_->claimGuestTop(vgein);

  if (record)
    recordWrite(CsrNumber::VSTOPEI);

  return true;
}


template <typename URV>
void
CsRegs<URV>::enableHenvcfgStce(bool flag)
{
  using CN = CsrNumber;

  // If flag is false, HENVCFG.STCE becomes read-only-zero.
  if (rv32_)
    {
      HenvcfghFields<uint32_t> hf{uint32_t(regs_.at(size_t(CN::HENVCFGH)).getReadMask())};
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::HENVCFGH)).setReadMask(hf.value_);

      hf = uint32_t(regs_.at(size_t(CN::HENVCFGH)).getWriteMask());
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::HENVCFGH)).setWriteMask(hf.value_);
    }
  else
    {
      HenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::HENVCFG)).getReadMask()};
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::HENVCFG)).setReadMask(hf.value_);

      hf = regs_.at(size_t(CN::HENVCFG)).getWriteMask();
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::HENVCFG)).setWriteMask(hf.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableMenvcfgStce(bool flag)
{
  using CN = CsrNumber;

  // If flag is false, MENVCFG.STCE becomes read-only-zero.
  if (rv32_)
    {
      MenvcfghFields<uint32_t> hf{uint32_t(regs_.at(size_t(CN::MENVCFGH)).getReadMask())};
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::MENVCFGH)).setReadMask(hf.value_);

      hf = uint32_t(regs_.at(size_t(CN::MENVCFGH)).getWriteMask());
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::MENVCFGH)).setWriteMask(hf.value_);
    }
  else
    {
      MenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::MENVCFG)).getReadMask()};
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::MENVCFG)).setReadMask(hf.value_);

      hf = regs_.at(size_t(CN::MENVCFG)).getWriteMask();
      hf.bits_.STCE = flag;
      regs_.at(size_t(CN::MENVCFG)).setWriteMask(hf.value_);
    }

  bool stce = menvcfgStce();
  enableHenvcfgStce(stce);
}


template <typename URV>
void
CsRegs<URV>::enableHenvcfgPbmte(bool flag)
{
  using CN = CsrNumber;

  if (rv32_)
    {
      HenvcfghFields<uint32_t> hf{uint32_t(regs_.at(size_t(CN::HENVCFGH)).getReadMask())};
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::HENVCFGH)).setReadMask(hf.value_);

      hf = uint32_t(regs_.at(size_t(CN::HENVCFGH)).getWriteMask());
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::HENVCFGH)).setWriteMask(hf.value_);
    }
  else
    {
      HenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::HENVCFG)).getReadMask()};
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::HENVCFG)).setReadMask(hf.value_);

      hf = regs_.at(size_t(CN::HENVCFG)).getWriteMask();
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::HENVCFG)).setWriteMask(hf.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableMenvcfgPbmte(bool flag)
{
  using CN = CsrNumber;

  if (rv32_)
    {
      HenvcfghFields<uint32_t> hf{uint32_t(regs_.at(size_t(CN::MENVCFGH)).getReadMask())};
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::MENVCFGH)).setReadMask(hf.value_);

      hf = uint32_t(regs_.at(size_t(CN::MENVCFGH)).getWriteMask());
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::MENVCFGH)).setWriteMask(hf.value_);
    }
  else
    {
      HenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::MENVCFG)).getReadMask()};
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::MENVCFG)).setReadMask(hf.value_);

      hf = regs_.at(size_t(CN::MENVCFG)).getWriteMask();
      hf.bits_.PBMTE = flag;
      regs_.at(size_t(CN::MENVCFG)).setWriteMask(hf.value_);
    }

  bool pbmte = menvcfgPbmte();
  enableHenvcfgPbmte(pbmte);
}


template <typename URV>
void
CsRegs<URV>::enableHenvcfgAdue(bool flag)
{
  using CN = CsrNumber;

  if (not rv32_)
    {
      auto ix = size_t(CN::HENVCFG);
      HenvcfgFields<uint64_t> hf{regs_.at(ix).getReadMask()};
      hf.bits_.ADUE = flag;
      regs_.at(ix).setReadMask(hf.value_);

      hf = regs_.at(ix).getWriteMask();
      hf.bits_.ADUE = flag;
      regs_.at(ix).setWriteMask(hf.value_);
    }
  else
    {
      auto ix = size_t(CN::HENVCFGH);
      HenvcfghFields<uint32_t> hf = static_cast<uint32_t>(regs_.at(ix).getReadMask());
      hf.bits_.ADUE = flag;
      regs_.at(ix).setReadMask(hf.value_);

      hf = regs_.at(ix).getWriteMask();
      hf.bits_.ADUE = flag;
      regs_.at(ix).setWriteMask(hf.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableMenvcfgAdue(bool flag)
{
  using CN = CsrNumber;

  if (not rv32_)
    {
      auto ix = size_t(CN::MENVCFG);
      MenvcfgFields<uint64_t> hf{regs_.at(ix).getReadMask()};
      hf.bits_.ADUE = flag;
      regs_.at(ix).setReadMask(hf.value_);

      hf = regs_.at(ix).getWriteMask();
      hf.bits_.ADUE = flag;
      regs_.at(ix).setWriteMask(hf.value_);
    }
  else
    {
      auto ix = size_t(CN::MENVCFGH);
      MenvcfghFields<uint32_t> hf = static_cast<uint32_t>(regs_.at(ix).getReadMask());
      hf.bits_.ADUE = flag;
      regs_.at(ix).setReadMask(hf.value_);

      hf = regs_.at(ix).getWriteMask();
      hf.bits_.ADUE = flag;
      regs_.at(ix).setWriteMask(hf.value_);
    }

  bool adue = menvcfgAdue();
  enableHenvcfgAdue(adue);
}


template <typename URV>
void
CsRegs<URV>::enableMenvcfgCde(bool flag)
{
  using CN = CsrNumber;

  if (not rv32_)
    {
      auto ix = size_t(CN::MENVCFG);
      MenvcfgFields<uint64_t> ef{regs_.at(ix).getReadMask()};
      ef.bits_.CDE = flag;
      regs_.at(ix).setReadMask(ef.value_);

      ef = regs_.at(ix).getWriteMask();
      ef.bits_.CDE = flag;
      regs_.at(ix).setWriteMask(ef.value_);
    }
  else
    {
      auto ix = size_t(CN::MENVCFGH);
      MenvcfghFields<uint32_t> ef = static_cast<uint32_t>(regs_.at(ix).getReadMask());
      ef.bits_.CDE = flag;
      regs_.at(ix).setReadMask(ef.value_);

      ef = regs_.at(ix).getWriteMask();
      ef.bits_.CDE = flag;
      regs_.at(ix).setWriteMask(ef.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableMenvcfgDte(bool flag)
{
  using CN = CsrNumber;

  if (not rv32_)
    {
      auto ix = size_t(CN::MENVCFG);
      MenvcfgFields<uint64_t> ef{regs_.at(ix).getReadMask()};
      ef.bits_.DTE = flag;
      regs_.at(ix).setReadMask(ef.value_);

      ef = regs_.at(ix).getWriteMask();
      ef.bits_.DTE = flag;
      regs_.at(ix).setWriteMask(ef.value_);
    }
  else
    {
      auto ix = size_t(CN::MENVCFGH);
      MenvcfghFields<uint32_t> ef = static_cast<uint32_t>(regs_.at(ix).getReadMask());
      ef.bits_.DTE = flag;
      regs_.at(ix).setReadMask(ef.value_);

      ef = regs_.at(ix).getWriteMask();
      ef.bits_.DTE = flag;
      regs_.at(ix).setWriteMask(ef.value_);
    }
}


template <typename URV>
void
CsRegs<URV>::enableSdtrig(bool flag)
{
  using CN = CsrNumber;
  sdtrigOn_ = flag;

  auto enableCsr = [this] (CN csrn, bool flag) {
    auto csr = findCsr(csrn);
    if (csr)
      csr->setImplemented(flag);
  };

  for (auto csrn : { CN::TSELECT, CN::TDATA1, CN::TDATA2, CN::TDATA3, CN::TINFO,
		     CN::TCONTROL, CN::MCONTEXT })
    enableCsr(csrn, flag);

  enableCsr(CN::SCONTEXT, flag and superEnabled_);
  enableCsr(CN::HCONTEXT, flag and superEnabled_ and hyperEnabled_);
  updateMscontext();
  updateHcontext();
  updateMedelegBreakpoint();
}


template <typename URV>
void
CsRegs<URV>::updateTcontrolFields()
{
  auto csr = findCsr(CsrNumber::TCONTROL);
  if (not csr)
    return;
  URV bits = URV(0x88);   // MTE and MPTE.
  auto mask = csr->getReadMask();
  csr->setReadMask(triggers_.isTcontrolEnabled() ? (mask | bits) : (mask & ~bits));
  triggers_.enableMachineMode(tcontrolMte());
}


template <typename URV>
void
CsRegs<URV>::updateMedelegBreakpoint()
{
  auto csr = findCsr(CsrNumber::MEDELEG);
  if (not csr)
    return;
  URV bit = URV(1) << URV(ExceptionCause::BREAKP);
  bool roz = sdtrigOn_ and triggers_.isTcontrolEnabled();
  auto mask = csr->getReadMask();
  csr->setReadMask(roz ? (mask & ~bit) : (mask | bit));
}


template <typename URV>
void
CsRegs<URV>::enableMscontext(bool flag)
{
  mscontextOn_ = flag;
  updateMscontext();
}


template <typename URV>
void
CsRegs<URV>::updateMscontext()
{
  using CN = CsrNumber;

  auto ms = findCsr(CN::MSCONTEXT);
  auto s = findCsr(CN::SCONTEXT);
  if (not ms or not s)
    return;

  if (not mscontextOn_)
    {
      ms->tie(nullptr);
      ms->definePrivilegeMode(PrivilegeMode::Machine);
      ms->setImplemented(false);
      return;
    }

  // Alias of scontext. The 0x7aa encoding is machine-level, but the spec makes
  // the alias accessible from S/HS as well as M and Debug. VS/VU are rejected
  // in isReadable.
  ms->tie(s->valuePtr_);
  ms->setWriteMask(s->getWriteMask());
  ms->setPokeMask(s->getPokeMask());
  ms->setReadMask(s->getReadMask());
  ms->setInitialValue(s->getResetValue());
  ms->definePrivilegeMode(PrivilegeMode::Supervisor);
  ms->setImplemented(s->isImplemented());
}


template <typename URV>
void
CsRegs<URV>::updateHcontext()
{
  using CN = CsrNumber;

  auto h = findCsr(CN::HCONTEXT);
  auto m = findCsr(CN::MCONTEXT);
  if (not h or not m)
    return;

  // Alias of mcontext.hcontext. Privilege stays supervisor (HS) and the CSR stays
  // a hypervisor register, so VS/VU cannot access it. M and Debug can.
  h->tie(m->valuePtr_);
  h->setWriteMask(m->getWriteMask());
  h->setPokeMask(m->getPokeMask());
  h->setReadMask(m->getReadMask());
  h->setInitialValue(m->getResetValue());
}


template <typename URV>
void
CsRegs<URV>::enableStee(bool flag)
{
  auto csr = findCsr(CsrNumber::C_MATP);
  if (csr)
    csr->setImplemented(flag);
}


template <typename URV>
bool
CsRegs<URV>::write(CsrNumber csrn, PrivilegeMode mode, URV value)
{
  using CN = CsrNumber;

  if (not isWriteable(csrn, mode, virtMode_))
    return false;

  auto csr = getImplementedCsr(csrn, virtMode_);
  if (not csr)
    return false;

  CN num = csr->getNumber();  // CSR may have been remapped from S to VS

  if (isPmpaddrLocked(num))
    {
      // Writing a locked PMPADDR register has no effect unless lock-bypass (RLB) is on.
      if (not pmpMgr_.ruleLockBypass())
        {
          recordWrite(num);
          return true;
        }
    }

  if (num >= CN::TDATA1 and num <= CN::TINFO)
    {
      if (not writeTrigger(num, mode, value))
	return false;
      recordWrite(num);
      return true;
    }

  // Write mask of SIP/SIE is a combined with that of MIP/MIE and
  // delgation registers.
  if (num == CN::SIP)
    return writeSip(value);
  if (num == CN::SIE)
    return writeSie(value);
  if (num == CN::MVIP)
    return writeMvip(value);
  if (aiaEnabled_ and num == CN::MIP)
    {
      if (updateVirtInterrupt(value, false))
        {
          recordWrite(CN::MIP);
          hyperWrite(csr);  // Reflect MIP on HIP
          return true;
        }
      return false;
    }

  if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    return writeSstateen(num, value);

  if ((num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3) or
      (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H))
    return writeHstateen(num, value);

  if (num == CN::MSTATUS or num == CN::SSTATUS or num == CN::VSSTATUS)
    {
      value &= csr->getWriteMask() & csr->getReadMask();
      value = legalizeMstatus(value);
      csr->write(value);  // Record write. Save previous value.

      // Write cannot modify SD bit of status: poke it. SD summarizes the stored FS, XS, VS and
      // MS fields, including read-only XS which is not part of the write mask.
      MstatusFields<URV> fields{csr->value()};
      fields.bits_.SD = (fields.bits_.FS == unsigned(FpStatus::Dirty) or
                         fields.bits_.XS == unsigned(FpStatus::Dirty) or
                         fields.bits_.VS == unsigned(VecStatus::Dirty) or
                         fields.bits_.MS == unsigned(VecStatus::Dirty)) ? 1 : 0;
      csr->poke(fields.value_);
      recordWrite(csrn);
      return true;
    }

  if (num == CN::MISA)
    {
      value = legalizeMisa(csr, value);
      csr->pokeNoMask(value);
      recordWrite(num);
      return true;
    }

  if (num == CN::MIREG)    return writeMireg (num, value);
  if (num == CN::MIREG2)   return writeMireg2(num, value);
  if (num == CN::MIREG3)   return writeMireg3(num, value);
  if (num == CN::MIREG4)   return writeMireg4(num, value);
  if (num == CN::MIREG5)   return writeMireg5(num, value);
  if (num == CN::MIREG6)   return writeMireg6(num, value);

  if (num == CN::SIREG)    return writeSireg (num, mode, virtMode_, value);
  if (num == CN::SIREG2)   return writeSireg2(num, mode, virtMode_, value);
  if (num == CN::SIREG3)   return writeSireg3(num, mode, virtMode_, value);
  if (num == CN::SIREG4)   return writeSireg4(num, mode, virtMode_, value);
  if (num == CN::SIREG5)   return writeSireg5(num, mode, virtMode_, value);
  if (num == CN::SIREG6)   return writeSireg6(num, mode, virtMode_, value);

  if (num == CN::VSIREG)   return writeVsireg (num, mode, virtMode_, value);
  if (num == CN::VSIREG2)  return writeVsireg2(num, mode, virtMode_, value);
  if (num == CN::VSIREG3)  return writeVsireg3(num, mode, virtMode_, value);
  if (num == CN::VSIREG4)  return writeVsireg4(num, mode, virtMode_, value);
  if (num == CN::VSIREG5)  return writeVsireg5(num, mode, virtMode_, value);
  if (num == CN::VSIREG6)  return writeVsireg6(num, mode, virtMode_, value);

  if (num == CN::MSECCFG)  return writeMseccfg(num, value);

  if (num == CN::MTOPEI)   return writeMtopei(true);
  if (num == CN::STOPEI)   return writeStopei(true);
  if (num == CN::VSTOPEI)  return writeVstopei(true);

  if (num == CN::MTOPSI)   return writeTopsi(/*isMachine=*/true, value);
  if (num == CN::STOPSI)   return writeTopsi(/*isMachine=*/false, value);

  if (aclic_ and num == CN::MITHRESHOLD)
    {
      csr->write(value);
      recordWrite(csrn);
      aclic_->setMithreshold(static_cast<uint16_t>(csr->read()));
      return true;
    }
  if (aclic_ and num == CN::SITHRESHOLD)
    {
      csr->write(value);
      recordWrite(csrn);
      aclic_->setSithreshold(static_cast<uint16_t>(csr->read()));
      return true;
    }

  if (aclic_ and num == CN::MISTATUS)
    {
      // mistatus owned bits: [16:8] pithreshprio, [7] psppush, [6] sppush.
      // Aliased bits write through to mstatus: [29:28] mpp, [27] mpie, [26] mpelp,
      // [20:19] VS, [18:17] FS, [0] mie.
      URV ownedMask = (URV(0x1FF) << 8) | (URV(3) << 6);
      csr->write(value & ownedMask);
      recordWrite(csrn);
      URV mstatusVal = peekMstatus();
      MstatusFields<URV> msf(mstatusVal);
      msf.bits_.MIE  = (value >> 0)  & 0x1;
      msf.bits_.FS   = (value >> 17) & 0x3;
      msf.bits_.VS   = (value >> 19) & 0x3;
      // MPELP: on RV64 in mstatus[41]; on RV32 in mstatush[9].
      if constexpr (sizeof(URV) == 8)
        msf.bits_.MPELP = (value >> 26) & 0x1;
      msf.bits_.MPIE = (value >> 27) & 0x1;
      msf.bits_.MPP  = (value >> 28) & 0x3;
      auto mstatusCsr = getImplementedCsr(CN::MSTATUS);
      if (mstatusCsr)
        {
          URV legal = legalizeMstatus(msf.value_);
          mstatusCsr->write(legal);
          mstatusCsr->poke(legal);
          recordWrite(CN::MSTATUS);
        }
      return true;
    }

  if (aclic_ and num == CN::SISTATUS)
    {
      // sistatus owned bits: [16:8] pithreshprio, [7] psppush, [6] sppush.
      // Aliased bits write through to sstatus: [28] spp, [27] spie, [26] spelp,
      // [20:19] VS, [18:17] FS, [0] sie.
      URV ownedMask = (URV(0x1FF) << 8) | (URV(3) << 6);
      csr->write(value & ownedMask);
      recordWrite(csrn);
      URV mstatusVal = peekMstatus();
      MstatusFields<URV> msf(mstatusVal);
      msf.bits_.SIE  = (value >> 0)  & 0x1;
      msf.bits_.FS   = (value >> 17) & 0x3;
      msf.bits_.VS   = (value >> 19) & 0x3;
      msf.bits_.SPELP = (value >> 26) & 0x1;
      msf.bits_.SPIE = (value >> 27) & 0x1;
      msf.bits_.SPP  = (value >> 28) & 0x1;
      auto mstatusCsr = getImplementedCsr(CN::MSTATUS);
      if (mstatusCsr)
        {
          URV legal = legalizeMstatus(msf.value_);
          mstatusCsr->write(legal);
          mstatusCsr->poke(legal);
          recordWrite(CN::MSTATUS);
        }
      return true;
    }

  auto prev = peek(num);

  if (num >= CN::PMPCFG0 and num <= CN::PMPCFG15)
    value = pmpMgr_.legalizePmpcfg(prev, value);
  else if (num >= CN::PMACFG0 and num <= CN::PMACFG15)
    value = URV(pmaMgr_.legalizePmacfg(prev, value));
  else if (num == CN::SRMCFG)
    value = legalizeSrmcfg(csr, prev, value);
  else if (num == CN::MENVCFG or num == CN::HENVCFG or num == CN::SENVCFG)
    value = legalizeEnvcfg(prev, value);
  else if (num == CN::SCTRDEPTH)
    value = legalizeSctrdepth(prev, value);
  else if ((num == CN::MTVEC or num == CN::STVEC) and (csr->getWriteMask() & 2) and
           (value & 3) == 2)
    value = (value & ~URV(3)) | (prev & 3);  // MODE 10 is reserved: keep the previous MODE.
  else if (num == CN::SCTRSTATUS)
    value = legalizeSctrstatus(prev, value);
  else if (num == CN::MNSTATUS)
    {
      using MNF = MnstatusFields;
      MNF mnf{value};
      if (mnf.bits_.NMIE == 0 and MNF{peekMnstatus()}.bits_.NMIE == 1)
	{
	  mnf.bits_.NMIE = 1;  // Attempt to clear mnstatus.nmie has no effect
	  value = mnf.value_;
	}

      // MNPP is encoded like MSTATUS.MPP: it holds only supported privilege modes.
      auto mnpp = PrivilegeMode{mnf.bits_.MNPP};
      auto prevMnpp = PrivilegeMode{MNF{peekMnstatus()}.bits_.MNPP};
      mnf.bits_.MNPP = unsigned(legalizePrivilegeMode(mnpp, prevMnpp));
      value = mnf.value_;
    }
  else if (num == CN::DCSR)
    value = legalizeDcsr(prev, value, csr->getWriteMask() & csr->getPokeMask());
  else if (num == CN::TSELECT)
    {
      if (value >= triggers_.size())
        {
          recordWrite(csrn);
          return true; // New value out of bounds. Preserve old.
        }
    }

  csr->write(value);
  recordWrite(csrn);

  if (num == CN::MENVCFG or num == CN::MENVCFGH)
    {
      bool stce = menvcfgStce();
      enableHenvcfgStce(stce); // MENVCFG.STCE off makes HENVCFG.STCE read-only zero.

      bool pbmte = menvcfgPbmte();
      enableHenvcfgPbmte(pbmte);

      bool adue = menvcfgAdue();
      enableHenvcfgAdue(adue);

      bool dte = menvcfgDte();
      enableSdt(dte); // MENVCFG.DTE off makes SDT and HENVCFG.DTE read-only zero.
      updateVsstatusSdt();
      updateMtval2();
    }
  else if (num == CN::HENVCFG or num == CN::HENVCFGH)
    updateVsstatusSdt();  // HENVCFG.DTE off makes VSSTATUS.SDT read-only zero.
  else if ((num >= CN::MHPMEVENT3 and num <= CN::MHPMEVENT31) or
           (num >= CN::MHPMEVENT3H and num <= CN::MHPMEVENT31H))
    mhpmeventWritten(num);
  else if (num == CN::FFLAGS or num == CN::FRM or num == CN::FCSR)
    updateFcsrGroupForWrite(num, value);   // fflags and frm are part of fcsr
  else if (num == CN::VXSAT or num == CN::VXRM or num == CN::VCSR)
    updateVcsrGroupForWrite(num, value);   // vxsat and vrm are part of vcsr
  else if (num == CN::MCOUNTEREN or num == CN::SCOUNTEREN or num == CN::HCOUNTEREN)
    updateCounterPrivilege();  // Reflect counter accessibility in user/supervisor.
  else if (num == CN::TCONTROL)
    triggers_.enableMachineMode(tcontrolMte());
  else
    hyperWrite(csr);   // Update hypervisor CSR aliased bits.

  // On RV32 the CDE and STCE bits are in MENVCFGH and HENVCFGH.
  if (num == CN::MENVCFG or num == CN::MENVCFGH or num == CN::SENVCFG or
      num == CN::HENVCFG or num == CN::HENVCFGH)
    {
      updateSstc();
      updateSsp();
      updateSmcdeleg();
    }

  return true;
}


template <typename URV>
bool
CsRegs<URV>::isWriteable(CsrNumber num, PrivilegeMode pm, bool vm) const
{
  if (not isReadable(num, pm, vm))
    return false;

  const Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  assert(csr);

  if (pm == PrivilegeMode::Supervisor  and  vm  and  num == CsrNumber::STIMECMP)
    {
      // In VS mode. See section 6.3.2 of AIA.
      auto hvi = peek(CsrNumber::HVICTL);
      HvictlFields fields(hvi);
      if (fields.bits_.VTI)
        return false;
    }

  return not csr->isReadOnly();
}


template <typename URV>
bool
CsRegs<URV>::isReadable(CsrNumber num, PrivilegeMode pm, bool vm) const
{
  const Csr<URV>* csr = getImplementedCsr(num, virtMode_);
  if (not csr)
    return false;

  // Privilege is that of the accessed CSR, not that of its virtual counterpart (a
  // custom U-mode CSR may map to an S-mode one in virtual mode).
  if (pm < getImplementedCsr(num)->privilegeMode())
    return false;

  // Debug spec 5.7.10: mscontext is not accessible from VS or VU.
  if (num == CsrNumber::MSCONTEXT and vm)
    return false;

  if (pm != PrivilegeMode::Machine and not isStateEnabled(num, pm, vm))
    return false;

  if (csr->isDebug() and not inDebugMode())
    return false;  // Debug-mode register.

  if (pm == PrivilegeMode::Supervisor and vm)
    {    // In VS mode. See section 6.3.2 of AIA.
      if (num == CsrNumber::SIP or num == CsrNumber::SIE or
          num == CsrNumber::SIPH or num == CsrNumber::SIEH)
        {
          auto hvi = peek(CsrNumber::HVICTL);
          HvictlFields fields(hvi);
          if (fields.bits_.VTI)
            return false;
        }

      // Smcdeleg Section 2: VS/VU reads of SCOUNTINHIBIT raise virtual-instruction when CDE=1.
      // Smcdeleg Section 3 (L865-L867): VS/VU reads of SCOUNTOVF raise virtual-instruction when CDE=1.
      if (smcdelegOn_ and menvcfgCde() and
          (num == CsrNumber::SCOUNTINHIBIT or num == CsrNumber::SCOUNTOVF))
        {
          return false;
        }
    }

  return true;
}


template <typename URV>
void
CsRegs<URV>::reset()
{
  for (auto& csr : regs_)
    if (csr.isImplemented())
      {
	csr.reset();
	if (hyperEnabled_ and csr.getNumber() == CsrNumber::MIDELEG)
	  {
	    // If hypervisor is enabled then VSEIP, VTSIP, VSSIP, and SGEIP bits
	    // of MIDELEG are read-only one.
	    auto sgeip = geilen_ ? URV(1) << 12 : URV(0);  // Bit SGEIP
	    URV vsBits = URV(0x444) | sgeip;
	    csr.pokeNoMask(csr.read() | vsBits);
	  }
      }

  triggers_.reset();
  mPerfRegs_.reset();
  triggers_.enableMachineMode(tcontrolMte());

  mdseacLocked_ = false;

  // Smctr/Ssctr: ctrEntries_ (the ctrsource/ctrtarget/ctrdata backing store),
  // ctrCycleCounter_, and ctrCcv_ are internal caches not addressed by any CsrNumber, so
  // the csr.reset() loop above (which only iterates regs_) never touches them -- unlike
  // sctrstatus.WRPTR and sctrctl/sctrdepth, which are plain Csr<URV> objects and so do
  // get reset above. Without this, a hart reset would leave every previously-recorded CTR
  // entry, and the in-flight elapsed-cycle/CCV state, fully intact and readable
  // afterward (smctr.adoc L250, L294, L652). Harmless to call unconditionally even when
  // Smctr/Ssctr are both disabled.
  clearCtrEntries();
  resetCtrCycleCounter();
}


template <typename URV>
bool
CsRegs<URV>::configCsr(std::string_view name, bool implemented, URV resetValue,
                       URV mask, URV pokeMask)
{
  auto iter = nameToNumber_.find(name);
  if (iter == nameToNumber_.end())
    return false;

  auto num = size_t(iter->second);
  if (num >= regs_.size())
    return false;

  return configCsr(CsrNumber(num), implemented, resetValue, mask, pokeMask);
}


template <typename URV>
bool
CsRegs<URV>::configCsrByUser(std::string_view name, bool implemented, URV resetValue,
			     URV mask, URV pokeMask, bool isDebug,
                             bool isHExt)
{
  auto iter = nameToNumber_.find(name);
  if (iter == nameToNumber_.end())
    return false;

  auto num = size_t(iter->second);
  if (num >= regs_.size())
    return false;

  auto csrn = CsrNumber(num);

  bool ok = configCsr(csrn, implemented, resetValue, mask, pokeMask);

  auto csr = findCsr(csrn);
  if (csr->isDebug() and not isDebug)
    {
      std::cerr << "Error: cannot set debug-mode CSR " << name << " as not debug-mode\n";
      return false;
    }
  csr->setIsDebug(isDebug);

  if (isHExt)
    {
      if (not isCustomCsr(csrn))
        {
          std::cerr << "Error: cannot mark non-custom CSR " << name << " as h-extension\n";
          return false;
        }
      customH_.push_back(csrn);
      csr->setHypervisor(true);
    }

  // Make user choice to disable a CSR sticky.
  if (not implemented and csr)
    {
      if (csr->isMandatory())
        std::cerr << "Warning: Cannot disable mandatory CSR " << csr->getName() << '\n';
      else
        csr->setUserDisabled(true);
    }

  return ok;
}


template <typename URV>
bool
CsRegs<URV>::configCsr(CsrNumber csrNum, bool implemented, URV resetValue,
                       URV mask, URV pokeMask)
{
  if (size_t(csrNum) >= regs_.size())
    {
      std::cerr << "Error: ConfigCsr: CSR number " << size_t(csrNum)
		<< " out of bound\n";
      return false;
    }

  auto& csr = regs_.at(size_t(csrNum));
  if (csr.isMandatory() and not implemented)
    {
      std::cerr << "Warning: CSR " << csr.getName() << " is mandatory and is being "
		<< "configured as not-implemented -- configuration ignored.\n";
      implemented = true;
    }

  if (csrNum == CsrNumber::SCONTEXT)
    {
      // data is bits 31:0. A config mask may tie more high bits to 0, not fewer.
      URV legal = URV(0xffffffff);
      mask &= legal;
      pokeMask &= legal;
      resetValue &= mask;
    }
  else if (csrNum == CsrNumber::MCONTEXT or csrNum == CsrNumber::HCONTEXT)
    {
      // hcontext field is bits 13:0. A config mask may tie more high bits to 0.
      URV legal = URV(0x3fff);
      mask &= legal;
      pokeMask &= legal;
      resetValue &= mask;
    }

  // SD is read-only and summarizes FS, XS, VS and MS: derive it from the configured reset value.
  if (csrNum == CsrNumber::MSTATUS)
    {
      MstatusFields<URV> rf(resetValue);
      rf.bits_.SD = (rf.bits_.FS == unsigned(FpStatus::Dirty) or
                     rf.bits_.XS == unsigned(FpStatus::Dirty) or
                     rf.bits_.VS == unsigned(VecStatus::Dirty) or
                     rf.bits_.MS == unsigned(VecStatus::Dirty)) ? 1 : 0;
      resetValue = rf.value_;
    }

  csr.setImplemented(implemented);
  csr.setInitialValue(resetValue);
  csr.setWriteMask(mask);
  csr.setPokeMask(pokeMask);
  csr.pokeNoMask(resetValue);

  if (csrNum == CsrNumber::SCONTEXT)
    {
      csr.setReadMask(URV(0xffffffff));
      updateMscontext();
    }
  else if (csrNum == CsrNumber::MCONTEXT or csrNum == CsrNumber::HCONTEXT)
    {
      csr.setReadMask(URV(0x3fff));
      if (csrNum == CsrNumber::HCONTEXT)
        {
          // The field lives in mcontext. Push this mask and reset onto it.
          auto mcontext = findCsr(CsrNumber::MCONTEXT);
          if (mcontext)
            {
              mcontext->setWriteMask(csr.getWriteMask());
              mcontext->setPokeMask(csr.getPokeMask());
              mcontext->setReadMask(URV(0x3fff));
              mcontext->setInitialValue(resetValue);
            }
        }
      updateHcontext();
    }

  if (csrNum == CsrNumber::MSTATUS)
    {
      // Update masks of sstatus.
      auto& sstatus = regs_.at(size_t(CsrNumber::SSTATUS));
      sstatus.setWriteMask(sstatus.getWriteMask() & csr.getWriteMask());
      sstatus.setPokeMask(sstatus.getPokeMask() & csr.getPokeMask());

      // Backward compatibility: If MSTATUS.XS is writable, make SSTATUS.XS writable.
      MstatusFields<URV> msf(csr.getWriteMask());
      MstatusFields<URV> ssf(sstatus.getWriteMask());
      ssf.bits_.XS = msf.bits_.XS;
      sstatus.setWriteMask(ssf.value_);

      // Same for pokable XS. If MSTATUS.XS pokable, so is SSTATUS.XS.
      msf = MstatusFields<URV>(csr.getPokeMask());
      ssf = MstatusFields<URV>(sstatus.getPokeMask());
      ssf.bits_.XS = msf.bits_.XS;
      sstatus.setPokeMask(ssf.value_);

      // Same for VSSTATUS.XS write mask
      auto& vsstatus = regs_.at(size_t(CsrNumber::VSSTATUS));
      msf = MstatusFields<URV>(csr.getWriteMask());
      MstatusFields<URV> vssf(vsstatus.getWriteMask());
      vssf.bits_.XS = msf.bits_.XS;
      vsstatus.setWriteMask(vssf.value_);

      // Same for VSSTATUS.XS poke mask
      msf = MstatusFields<URV>(csr.getPokeMask());
      vssf = MstatusFields<URV>(vsstatus.getPokeMask());
      vssf.bits_.XS = msf.bits_.XS;
      vsstatus.setPokeMask(vssf.value_);
    }

  return true;
}


template <typename URV>
bool
CsRegs<URV>::configMachineModePerfCounters(unsigned numCounters, bool cof)
{
  if (numCounters > 29)
    {
      std::cerr << "Error: No more than 29 machine mode performance counters "
		<< "can be defined\n";
      return false;
    }

  unsigned errors = 0;

  for (unsigned i = 0; i < 29; ++i)
    {
      URV resetValue = 0, mask = ~URV(0), pokeMask = ~URV(0);
      uint64_t evMask = ~uint64_t(0), evPokeMask = ~uint64_t(0);  // Event regs masks

      // If counter overflow is on, then bits 56 and 57 are reserved.
      if (cof)
        {
          MhpmeventFields fields{0};
          fields.bits_.res = ~fields.bits_.res;  // Set reserved bits to all ones
          evMask &= ~fields.value_;        // Clear reserved bits in mask
          evPokeMask &= ~fields.value_;    // Clear reserved bits in mask
        }

      if (i >= numCounters)
        mask = pokeMask = evMask = evPokeMask = 0;

      CsrNumber csrNum = advance(CsrNumber::MHPMCOUNTER3, i);
      if (not configCsr(csrNum, true, resetValue, mask, pokeMask))
        errors++;

      csrNum = advance(CsrNumber::MHPMEVENT3, i);
      if (not configCsr(csrNum, true, resetValue, evMask, evPokeMask))
        errors++;

      if (rv32_)
         {
           csrNum = advance(CsrNumber::MHPMCOUNTER3H, i);
           if (not configCsr(csrNum, true, resetValue, mask, pokeMask))
             errors++;

           // MHPMEVENT3H to MHPMEVENT31H exist only with Sscofpmf.
           csrNum = advance(CsrNumber::MHPMEVENT3H, i);
           if (not configCsr(csrNum, cof, resetValue, evMask >> 32, evPokeMask >> 32))
             errors++;
         }
    }

  if (errors == 0)
    {
      mPerfRegs_.config(numCounters);
      tiePerfCounters(mPerfRegs_.counters_);
    }

  return errors == 0;
}


template <typename URV>
bool
CsRegs<URV>::configUserModePerfCounters(unsigned numCounters)
{
  if (numCounters > mPerfRegs_.size())
    {
      std::cerr << "Error: User mode number of performance counters (" << numCounters
                << ") cannot exceed that of machine mode ("
                << mPerfRegs_.size() << '\n';
      return false;
    }

  unsigned errors = 0;

  // Configure numCouters. These will be tied to the corresponding
  // machine perf counters in tiePerfCounters.
  for (unsigned i = 0; i < 29; ++i)
    {
      URV resetValue = 0, mask = ~URV(0), pokeMask = ~URV(0);
      if (i >= numCounters)
	mask = pokeMask = 0;

      CsrNumber csrNum = advance(CsrNumber::HPMCOUNTER3, i);
      if (not configCsr(csrNum, false, resetValue, mask, pokeMask))
	errors++;

      if (rv32_)
         {
	   csrNum = advance(CsrNumber::HPMCOUNTER3H, i);
	   if (not configCsr(csrNum, false, resetValue, mask, pokeMask))
	     errors++;
	 }
    }

  return errors == 0;
}


template <typename URV>
void
CsRegs<URV>::updateFcsrGroupForWrite(CsrNumber number, URV value)
{
  if (number == CsrNumber::FFLAGS)
    {
      auto fcsr = getImplementedCsr(CsrNumber::FCSR);
      if (fcsr)
	{
	  FcsrFields fields{fcsr->read()};
	  fields.bits_.FFLAGS = value;
	  fcsr->write(fields.value_);
	  // recordWrite(CsrNumber::FCSR);
	}
      return;
    }

  if (number == CsrNumber::FRM)
    {
      auto fcsr = getImplementedCsr(CsrNumber::FCSR);
      if (fcsr)
	{
	  FcsrFields fields{fcsr->read()};
	  fields.bits_.FRM = value;
	  fcsr->write(fields.value_);
	  // recordWrite(CsrNumber::FCSR);
          setSimulatorRoundingMode(RoundingMode(fields.bits_.FRM));
	}
      return;
    }

  if (number == CsrNumber::FCSR)
    {
      FcsrFields fields{value};
      auto fflags = getImplementedCsr(CsrNumber::FFLAGS);
      if (fflags and fflags->read() != fields.bits_.FFLAGS)
	{
	  fflags->write(fields.bits_.FFLAGS);
	  // recordWrite(CsrNumber::FFLAGS);
	}

      auto frm = getImplementedCsr(CsrNumber::FRM);
      if (frm and frm->read() != fields.bits_.FRM)
	{
	  frm->write(fields.bits_.FRM);
	  // recordWrite(CsrNumber::FRM);
	}
      setSimulatorRoundingMode(RoundingMode(fields.bits_.FRM));
    }
}


template <typename URV>
void
CsRegs<URV>::updateFcsrGroupForPoke(CsrNumber number, URV value)
{
  if (number == CsrNumber::FFLAGS)
    {
      auto fcsr = getImplementedCsr(CsrNumber::FCSR);
      if (fcsr)
	{
	  FcsrFields fields{fcsr->read()};
	  fields.bits_.FFLAGS = value;
	  fcsr->poke(fields.value_);
	}
      return;
    }

  if (number == CsrNumber::FRM)
    {
      auto fcsr = getImplementedCsr(CsrNumber::FCSR);
      if (fcsr)
	{
	  FcsrFields fields{fcsr->read()};
	  fields.bits_.FRM = value;
	  fcsr->poke(fields.value_);
	}
      return;
    }

  if (number == CsrNumber::FCSR)
    {
      FcsrFields fields{value};
      auto fflags = getImplementedCsr(CsrNumber::FFLAGS);
      if (fflags and fflags->read() != fields.bits_.FFLAGS)
        fflags->poke(fields.bits_.FFLAGS);

      auto frm = getImplementedCsr(CsrNumber::FRM);
      if (frm and frm->read() != fields.bits_.FRM)
        frm->poke(fields.bits_.FRM);
    }
}


template <typename URV>
void
CsRegs<URV>::updateVcsrGroupForWrite(CsrNumber number, URV value)
{
  if (number == CsrNumber::VXSAT)
    {
      auto vcsr = getImplementedCsr(CsrNumber::VCSR);
      if (vcsr)
	{
          URV mask = 1;
	  URV vcsrVal = vcsr->read();
          vcsrVal = (vcsrVal & ~mask) | (value & mask);
	  vcsr->write(vcsrVal);
	  // recordWrite(CsrNumber::VCSR);
	}
      return;
    }

  if (number == CsrNumber::VXRM)
    {
      auto vcsr = getImplementedCsr(CsrNumber::VCSR);
      if (vcsr)
	{
	  URV vcsrVal = vcsr->read();
          URV mask = URV(VecRoundingMode::VcsrMask);
          URV shift = URV(VecRoundingMode::VcsrShift);
          vcsrVal = (vcsrVal & ~mask) | ((value << shift) & mask);
	  vcsr->write(vcsrVal);
	  // recordWrite(CsrNumber::VCSR);
	}
      return;
    }

  if (number == CsrNumber::VCSR)
    {
      URV newVal = value & 1;
      auto vxsat = getImplementedCsr(CsrNumber::VXSAT);
      if (vxsat and vxsat->read() != newVal)
	{
	  vxsat->write(newVal);
	  // recordWrite(CsrNumber::VXSAT);
	}

      newVal = (value & URV(VecRoundingMode::VcsrMask)) >> URV(VecRoundingMode::VcsrShift);
      auto vxrm = getImplementedCsr(CsrNumber::VXRM);
      if (vxrm and vxrm->read() != newVal)
	{
	  vxrm->write(newVal);
	  // recordWrite(CsrNumber::VXRM);
	}
    }
}


template <typename URV>
void
CsRegs<URV>::updateVcsrGroupForPoke(CsrNumber number, URV value)
{
  if (number == CsrNumber::VXSAT)
    {
      auto vcsr = getImplementedCsr(CsrNumber::VCSR);
      if (vcsr)
	{
          URV mask = 1;
	  URV vcsrVal = vcsr->read();
          vcsrVal = (vcsrVal & ~mask) | (value & mask);
	  vcsr->poke(vcsrVal);
	}
      return;
    }

  if (number == CsrNumber::VXRM)
    {
      auto vcsr = getImplementedCsr(CsrNumber::VCSR);
      if (vcsr)
	{
	  URV vcsrVal = vcsr->read();
          URV mask = URV(VecRoundingMode::VcsrMask);
          URV shift = URV(VecRoundingMode::VcsrShift);
          vcsrVal = (vcsrVal & ~mask) | ((value << shift) & mask);
	  vcsr->poke(vcsrVal);
	}
      return;
    }

  if (number == CsrNumber::VCSR)
    {
      URV newVal = value & 1;
      auto vxsat = getImplementedCsr(CsrNumber::VXSAT);
      if (vxsat and vxsat->read() != newVal)
        vxsat->poke(newVal);

      newVal = (value & URV(VecRoundingMode::VcsrMask)) >> URV(VecRoundingMode::VcsrShift);
      auto vxrm = getImplementedCsr(CsrNumber::VXRM);
      if (vxrm and vxrm->read() != newVal)
        vxrm->poke(newVal);
    }
}


template <typename URV>
void
CsRegs<URV>::recordWrite(CsrNumber num)
{
  if (not recordWrite_)
    return;
  auto& lwr = lastWrittenRegs_;
  auto ix = unsigned(num);

  // When CSR with corresponds virtual CSR is written (e.g. stval and
  // vstval), mark the virtual CSR so that it gets reported as modified.
  if (virtMode_ and ix < regs_.size() and regs_.at(ix).mapsToVirtual())
    {
      CsrNumber vnum = regs_.at(ix).virtualCounterpart();
      if (std::find(lwr.begin(), lwr.end(), vnum) == lwr.end())
	lwr.push_back(vnum);
      return;
    }

  if (std::find(lwr.begin(), lwr.end(), num) == lwr.end())
    lwr.push_back(num);
}


template <typename URV>
void
CsRegs<URV>::defineMachineRegs()
{
  URV rom = 0;        // Read-only mask: no bit writeable.
  URV wam = ~URV(0);  // Write-all mask: all bits writeable.

  bool mand = true;  // Mandatory.
  bool imp = true;   // Implemented.

  using Csrn = CsrNumber;

  // Machine info.
  defineCsr("mvendorid",  Csrn::MVENDORID,  mand, imp, 0, rom, rom);
  defineCsr("marchid",    Csrn::MARCHID,    mand, imp, 0, rom, rom);
  defineCsr("mimpid",     Csrn::MIMPID,     mand, imp, 0, rom, rom);
  defineCsr("mhartid",    Csrn::MHARTID,    mand, imp, 0, rom, rom);
  defineCsr("mconfigptr", Csrn::MCONFIGPTR, mand, imp, 0, rom, rom);

  // Machine status setup.

  // mstatus
  //           S R       S T T T M S M X  F  M  V  S M U S U M R S U
  //           D E       P S W V X U P S  S  P  S  P P B P P I E I I
  //             S       E R   M R M R       P     P I E I I E S E E
  //                     L           V               E   E E
  URV mask = 0b0'0000000'0'1'1'1'1'1'1'00'11'11'11'1'1'0'1'0'1'0'1'0;
  URV val =  0b0'0000000'0'0'0'0'0'0'0'00'00'11'00'0'0'0'0'0'0'0'0'0;
  if (not rv32_)
    {
      // SXL and UXL (currently not writable).
      val |= uint64_t(0b1010) << 32;   // Value of SXL and UXL : sxlen=uxlen=64
    }
  URV pokeMask = mask | (URV(1) << (sizeof(URV)*8 - 1));  // Make SD pokable.
  pokeMask |= URV(3) << 15; // Make XS pokable.

  defineCsr("mstatus", Csrn::MSTATUS, mand, imp, val, mask, pokeMask);
  if (rv32_)
    {
      // SBE and MBE. Bit 8 is WPRI. GVA/MPV, MPELP, and MDT are made
      // writable by enableHypervisorMode, enableZicfilp, and enableSmdbltrp.
      mask = 0x00000030;
      defineCsr("mstatush", Csrn::MSTATUSH, mand, imp, 0, mask, mask);
      markHighLowPair(Csrn::MSTATUSH, Csrn::MSTATUS);
    }

  val = 0x4034112d;  // MISA: acdfimvsu
  if constexpr (sizeof(URV) == 8)
    val = 0x800000000034112d;  // MISA: acdfimvsu
  defineCsr("misa", Csrn::MISA, mand, imp, val, rom, rom);

  // Bits corresponding to reserved exceptions are hardwired to zero in medeleg.
  // Same for double_trap (16) and m_mode_env_call (11).
  URV hard0 = ( (URV(1) << unsigned(ExceptionCause::M_ENV_CALL))  |
		(URV(1) << unsigned(ExceptionCause::DOUBLE_TRAP)) |
		(URV(1) << unsigned(ExceptionCause::RESERVED0))   |
		(URV(1) << unsigned(ExceptionCause::RESERVED1)) );
  mask = wam & ~ hard0;
  defineCsr("medeleg", Csrn::MEDELEG, !mand, !imp, 0, mask, mask);
  if (sizeof(URV) == 4)
    {
      defineCsr("medelegh", Csrn::MEDELEGH, !mand, !imp, 0, 0, 0);
      markHighLowPair(Csrn::MEDELEGH, Csrn::MEDELEG);
    }

  mask = 0x3eee;   // Bits 0, 4, 8, 14 and 15 are read-only zero.
  defineCsr("mideleg", Csrn::MIDELEG, !mand, !imp, 0, mask, mask);

  // By default the bits corresponding to the M/S/H interrupts are writable. This is
  // modified at run-time based on enabled extensions and user configurations.
  URV mieMask = 0x3eee;
  defineCsr("mie", Csrn::MIE, mand, imp, 0, mieMask, mieMask);

  // Initial value of 0: vectored interrupt. Mask of ~2 to make bit 1
  // non-writable.
  mask = ~URV(2);
  defineCsr("mtvec", Csrn::MTVEC, mand, imp, 0, mask, mask);

  mask = pokeMask = 0xffffffff;  // Only least sig 32 bits writable
  defineCsr("mcounteren", Csrn::MCOUNTEREN, !mand, imp, 0, mask, pokeMask);

  mask = 0xfffffffd;  // Least sig 32 bis writable except for bit 1 (TM).
  auto mci = defineCsr("mcountinhibit", Csrn::MCOUNTINHIBIT, !mand, imp, 0, mask, mask);

  // Aliased to mcountinhibit. Only bits corresponding to delegated counters (set-bits in
  // mcounteren) are visible.
  auto sci = defineCsr("scountinhibit", Csrn::SCOUNTINHIBIT, !mand, !imp, 0, 0, mask);
  sci->setReadMask(0);  // Default. This changes when mcounteren is updated.
  sci->tie(mci->valuePtr_);

  // Machine trap handling: mscratch and mepc.
  defineCsr("mscratch", Csrn::MSCRATCH, mand, imp, 0, wam, wam);
  mask = ~URV(1);  // Bit 0 of MEPC is not writable.
  defineCsr("mepc", Csrn::MEPC, mand, imp, 0, mask, mask);

  // All bits of mcause writeable.
  defineCsr("mcause", Csrn::MCAUSE, mand, imp, 0, wam, wam);
  defineCsr("mtval", Csrn::MTVAL, mand, imp, 0, wam, wam);

  // MIP is read-only for CSR instructions but the bits corresponding
  // to defined interrupts are modifiable.
  defineCsr("mip", CsrNumber::MIP, mand, imp, 0, rom /*write*/, mieMask /*poke*/);

  // Physical memory protection. Odd-numbered PMPCFG are only present
  // in 32-bit implementations.
  uint64_t cfgMask = 0x9f9f9f9f;
  if (not rv32_)
    cfgMask = 0x9f9f9f9f9f9f9f9fL;
  for (unsigned i = 0; i < 16; ++i)
    {
      bool implemented = rv32_ or (i & 1) == 0;  // Only even numbered CSRs in rv64
      bool mandatory = rv32_ or (i & 1) == 0;
      std::string name = std::string("pmpcfg") + std::to_string(i);
      Csrn csrn = Csrn(unsigned(Csrn::PMPCFG0) + i);
      defineCsr(name, csrn, mandatory, implemented, 0, cfgMask, cfgMask);
    }

  uint64_t pmpMask = 0xffffffff;
  if (not rv32_)
    pmpMask = 0x003f'ffff'ffff'ffffL; // Top 10 bits are zeros

  for (unsigned i = 0; i < 64; ++i)
    {
      std::string name = std::string("pmpaddr") + std::to_string(i);
      Csrn num = Csrn{unsigned(Csrn::PMPADDR0) + i};
      defineCsr(std::move(name), num, mand, imp, 0, pmpMask, pmpMask);
    }

  URV menvMask = 0xfd;
  if constexpr (sizeof(URV) == 8)
    menvMask = 0xf8000003000000fd;
  defineCsr("menvcfg", Csrn::MENVCFG, !mand, imp, 0, menvMask, menvMask);
  if (rv32_)
    {
      menvMask = 0xf8000000;   // Least sig 2 bits are PMM and are roz on rv32.
      defineCsr("menvcfgh", Csrn::MENVCFGH, !mand, imp, 0, menvMask, menvMask);
      markHighLowPair(Csrn::MENVCFGH, Csrn::MENVCFG);
    }

  URV mseMask = 0x707;
  if constexpr (sizeof(URV) == 8)
    mseMask |= 0x300000000;
  auto seccfg = defineCsr("mseccfg", Csrn::MSECCFG, !mand, imp, 0, mseMask, mseMask);
  seccfg->setReadMask(0);  // All bits read-only zero until affected extensions eanbled.
  if (rv32_)
    {
      auto seccfgh = defineCsr("mseccfgh", Csrn::MSECCFGH, !mand, imp, 0, rom, rom);
      seccfgh->setReadMask(0);
      markHighLowPair(Csrn::MSECCFGH, Csrn::MSECCFG);
    }

  // Machine Counter/Timers.
  defineCsr("mcycle",    Csrn::MCYCLE,    mand, imp, 0, wam, wam);
  defineCsr("minstret",  Csrn::MINSTRET,  mand, imp, 0, wam, wam);
  if (rv32_)
    {
      defineCsr("mcycleh",   Csrn::MCYCLEH,   mand, imp, 0, wam, wam);
      markHighLowPair(Csrn::MCYCLEH, Csrn::MCYCLE);

      defineCsr("minstreth", Csrn::MINSTRETH, mand, imp, 0, wam, wam);
      markHighLowPair(Csrn::MINSTRETH, Csrn::MINSTRET);
    }

  // Non maskable interrupts.
  defineCsr("mnscratch", Csrn::MNSCRATCH, !mand, !imp, 0, wam, wam);

  mask = ~URV(1); // Bit 0 of MNEPC is not writeable
  defineCsr("mnepc", Csrn::MNEPC, !mand, !imp, 0, mask, mask);

  defineCsr("mncause", Csrn::MNCAUSE, !mand, !imp, 0, wam, wam);

  mask = 0b1101010001000;  // Fields MNPP, MNPELP, MNPV, and NMIE writeable.
  defineCsr("mnstatus", Csrn::MNSTATUS, !mand, !imp, 0b0000, mask, pokeMask);

  // Define mhpmcounter3/mhpmcounter3h to mhpmcounter31/mhpmcounter31h
  // as write-anything/read-zero (user can change that in the config
  // file by setting the number of writeable counters). Same for
  // mhpmevent3/mhpmevent3h to mhpmevent3h/mhpmevent31h. The
  // mhpmevent3h to mhpmevent31h CSRs exist only with Sscofpmf (see
  // enableSscofpmf).
  for (unsigned i = 3; i <= 31; ++i)
    {
      auto ctrNum = advance(CsrNumber::MHPMCOUNTER3, i - 3);
      std::string name = "mhpmcounter" + std::to_string(i);
      defineCsr(name, ctrNum, mand, imp, 0, rom, rom);

      auto evntNum = advance(CsrNumber::MHPMEVENT3, i - 3);
      name = "mhpmevent" + std::to_string(i);
      defineCsr(std::move(name), evntNum, mand, imp, 0, rom, rom);

      if (rv32_)
        {
          // High register counterpart of mhpmcounter.
          name = "mhpmcounter" + std::to_string(i) + "h";
          auto hctrNum = advance(CsrNumber::MHPMCOUNTER3H, i - 3);
          defineCsr(std::move(name), hctrNum, mand, imp, 0, rom, rom);
	  markHighLowPair(hctrNum, ctrNum);

          auto hevntNum = advance(CsrNumber::MHPMEVENT3H, i - 3);
          name = "mhpmevent" + std::to_string(i) + "h";
          defineCsr(std::move(name), hevntNum, !mand, !imp, 0, rom, rom);
	  markHighLowPair(hevntNum, evntNum);
        }
    }

  // Machine control transfer records control (Smctr). Mandatory bits: U(0)/S(1)/M(2)/BPFRZ(11).
  // Also implemented (chosen to support): RASEMU(7), STE(8), MTE(9), and the full
  // transfer-type-filter bank (bits 33-37, 40-47). LCOFIFRZ(12) is toggled on/off together
  // with Sscofpmf -- see enableSscofpmf. Custom[3:0] (bits 60-63) and all WPRI gaps are not
  // writable and read as zero (no custom extension defined -- smctr.adoc L763/L763b). Per
  // smctr.adoc L114, RV32 cannot access bits 63:32 (no mctrctlh in this spec revision), so
  // the low-32-bit mask below is all that is reachable when URV is 32 bits.
  URV mctrctlMask = 0x00000b87;
  if constexpr (sizeof(URV) == 8)
    mctrctlMask = 0x0000ff3e00000b87ULL;
  defineCsr("mctrctl", Csrn::MCTRCTL, !mand, !imp, 0, mctrctlMask, mctrctlMask);

  // add CSR fields
  addMachineFields();
}


template <typename URV>
void
CsRegs<URV>::tiePerfCounters(std::vector<uint64_t>& counters)
{
  // Since the user-mode counters are a shadow of their machine-mode
  // counterparts, we tie them as well regardless of whether or not
  // they are configured.

  if (rv32_)
    {
      // Tie each mhpmcounter CSR value to the least significant 4
      // bytes of the corresponding counters_ entry. Tie each
      // mhpmcounterh CSR value to the most significan 4 bytes of the
      // corresponding counters_ entry.
      for (unsigned num = 3; num <= 31; ++num)
	{
	  unsigned ix = num - 3;
	  if (ix >= counters.size())
	    break;

	  unsigned highIx = ix +  unsigned(CsrNumber::MHPMCOUNTER3H);
	  Csr<URV>& csrHigh = regs_.at(highIx);
	  // URV* low = reinterpret_cast<URV*>(&counters.at(ix));
          // URV* high = low + 1;
          auto arr = util::view_arith_as_arr_of<uint32_t>(counters.at(ix));
	  csrHigh.tie((URV*) &arr[1]);

	  unsigned lowIx = ix +  unsigned(CsrNumber::MHPMCOUNTER3);
	  Csr<URV>& csrLow = regs_.at(lowIx);
	  csrLow.tie((URV*) &arr[0]);

          // Tie the user-mode performance counter to their
          // machine-mode counterparts.
          highIx = ix +  unsigned(CsrNumber::HPMCOUNTER3H);
          regs_.at(highIx).tie((URV*) &arr[1]);
          lowIx = ix +  unsigned(CsrNumber::HPMCOUNTER3);
          regs_.at(lowIx).tie((URV*) &arr[0]);
	}
    }
  else
    {
      for (unsigned num = 3; num <= 31; ++num)
	{
	  unsigned ix = num - 3;
	  if (ix >= counters.size())
	    break;
	  unsigned csrIx = ix +  unsigned(CsrNumber::MHPMCOUNTER3);
	  Csr<URV>& csr = regs_.at(csrIx);
	  csr.tie((URV*) &counters.at(ix));

          // Tie user-mode perf register to corresponding machine mode reg.
          csrIx = ix +  unsigned(CsrNumber::HPMCOUNTER3);
          regs_.at(csrIx).tie((URV*) &counters.at(ix));
	}
    }
}


template <typename URV>
void
CsRegs<URV>::defineSupervisorRegs()
{
  bool mand = true;   // Mandatory.
  bool imp = true;    // Implemented.
  URV wam = ~ URV(0); // Write-all mask: all bits writeable.

  // Supervisor trap SETUP_CSR.

  using Csrn = CsrNumber;

  // sstatus
  //           S M  R    S T T T M S M X  F  M  V  S M U S R M R S R
  //           D S  E    P S W V X U P S  S  P  S  P P B P E I E I E
  //                S    E R   M R M R       P     P I E I S E S E S
  //                     L           V               E   E  
  URV mask = 0b0'00'0000'0'0'0'0'1'1'0'00'11'00'11'1'0'0'1'0'0'0'1'0;
  URV pokeMask = mask | (URV(1) << (sizeof(URV)*8 - 1));  // Make SD pokable.
  pokeMask |= URV(3) << 15;  // Make XS pokable.
  defineCsr("sstatus",    Csrn::SSTATUS,    !mand, !imp, 0, mask, pokeMask);

  auto sstatus = findCsr(Csrn::SSTATUS);
  if (sstatus)
    {
      // SSTATUS tied to MSTATUS but not all bits are readable.
      sstatus->setReadMask(0x800de762L);
      if constexpr (sizeof(URV) == 8)
	sstatus->setReadMask(0x80000003000de762L);
      sstatus->setMapsToVirtual(true);
    }

  // SSTATUS shadows MSTATUS
  auto mstatus = findCsr(Csrn::MSTATUS);
  if (sstatus and mstatus)
    sstatus->tie(mstatus->valuePtr_);

  mask = ~URV(2);
  defineCsr("stvec",      Csrn::STVEC,      !mand, !imp, 0, mask, mask);

  mask = pokeMask = 0xffffffff;  // Only least sig 32 bits writable
  defineCsr("scounteren", Csrn::SCOUNTEREN, !mand, !imp, 0, mask, pokeMask);

  // Supervisor Trap Handling 
  defineCsr("sscratch",   Csrn::SSCRATCH,   !mand, !imp, 0, wam, wam);
  mask = ~URV(1);  // Bit 0 of SEPC is not writable.
  defineCsr("sepc",       Csrn::SEPC,       !mand, !imp, 0, mask, mask);
  defineCsr("scause",     Csrn::SCAUSE,     !mand, !imp, 0, wam, wam);
  defineCsr("stval",      Csrn::STVAL,      !mand, !imp, 0, wam, wam);

  // Bits of SIE appear hardwired to zero unless delegated. By default bits LCOFIE, SSIE,
  // STIE, SEIE, MSIE, MTIE, and MEIE are writable when delegated.
  mask = 0x2aaa;
  defineCsr("sie",        Csrn::SIE,        !mand, !imp, 0, mask, mask);
  auto sie = findCsr(Csrn::SIE);
  auto mie = findCsr(Csrn::MIE);
  if (sie and mie)
    sie->tie(mie->valuePtr_);

  // Bits of SIP appear hardwired to zreo unless delegated.
  mask = 0x2002;  // Only bits LCOFIP and SSIP bit writable (when delegated)
  defineCsr("sip",        Csrn::SIP,        !mand, !imp, 0, mask, mask);

  auto sip = findCsr(Csrn::SIP);
  auto mip = findCsr(Csrn::MIP);
  if (sip and mip)
    sip->tie(mip->valuePtr_); // Sip is a shadow if mip

  mask = 0xfd;
  if constexpr (sizeof(URV) == 8)
    mask = 0x00000003000000fd;  // PMM field writable.
  defineCsr("senvcfg",    Csrn::SENVCFG,    !mand, !imp, 0, mask, mask);

  mask = 0;
  defineCsr("scountovf",  Csrn::SCOUNTOVF,  !mand, !imp, 0, mask, 0xfffffff8);

  // Supervisor Protection and Translation 
  defineCsr("satp",       Csrn::SATP,       !mand, !imp, 0, wam, wam);

  // Supervisor time compare.
  defineCsr("stimecmp",   Csrn::STIMECMP,   !mand, !imp, 0, wam, wam);

  // The high half must be defined (so that it has its own number): setMapsToVirtual below
  // derives the VS counterpart (VSTIMECMPH) from the CSR number.
  if (rv32_)
    {
      auto csr = defineCsr("stimecmph", Csrn::STIMECMPH, !mand, !imp, 0, wam, wam);
      if (csr)
        markHighLowPair(Csrn::STIMECMPH, Csrn::STIMECMP);
    }

  // Supervisor control transfer records control (Smctr/Ssctr -- implemented whenever
  // either extension is enabled, see CsRegs::updateCtrImplemented). Not independent
  // storage: it is mctrctl's storage viewed through a mask that hides the M(2) and
  // MTE(9) bits from S-mode (smctr.adoc L121) -- mirrors the sstatus/mstatus tie()
  // pattern above.
  {
    URV sctrctlMask = 0x00000983;
    if constexpr (sizeof(URV) == 8)
      sctrctlMask = 0x0000ff3e00000983ULL;
    defineCsr("sctrctl", Csrn::SCTRCTL, !mand, !imp, 0, sctrctlMask, sctrctlMask);
    auto sctrctl = findCsr(Csrn::SCTRCTL);
    auto mctrctl = findCsr(Csrn::MCTRCTL);
    if (sctrctl)
      sctrctl->setReadMask(sctrctlMask);  // Hide M/MTE from reads too.
    if (sctrctl and mctrctl)
      sctrctl->tie(mctrctl->valuePtr_);
  }

  // Supervisor control transfer records depth (Smctr/Ssctr). DEPTH field at bits 2:0;
  // reserved encodings are rejected by legalizeSctrdepth (reject-and-keep-previous WARL
  // idiom).
  defineCsr("sctrdepth", Csrn::SCTRDEPTH, !mand, !imp, 0, 0x7, 0x7);

  // Supervisor control transfer records status (Smctr/Ssctr). WRPTR at bits 7:0 (only the low
  // log2(depth) bits are live for the current SCTRDEPTH -- see ctrWrptrMask()), FROZEN at
  // bit 31; the rest is WPRI/read-only-0.
  defineCsr("sctrstatus", Csrn::SCTRSTATUS, !mand, !imp, 0, 0x800000ff, 0x800000ff);

  // Mark supervisor CSR that maps to virtual supervisor counterpart
  for (auto csrn : { Csrn::SSTATUS, Csrn::SIE, Csrn::STVEC,
		     Csrn::SSCRATCH, Csrn::SEPC,
		     Csrn::SCAUSE, Csrn::STVAL, Csrn::SIP,
		     Csrn::SATP, Csrn::STIMECMP, Csrn::SCTRCTL })
    {
      auto csr = findCsr(csrn);
      if (csr)
	csr->setMapsToVirtual(true);
    }

  if (rv32_)
    {
      auto csr = findCsr(Csrn::STIMECMPH);
      if (csr)
	csr->setMapsToVirtual(true);
    }

  // add CSR fields
  addSupervisorFields();
}


template <typename URV>
void
CsRegs<URV>::defineUserRegs()
{
  bool mand = true;    // Mandatory.
  bool imp  = true;    // Implemented.
  URV  wam  = ~URV(0); // Write-all mask: all bits writeable.

  using CN = CsrNumber;

  // User Counter/Timers
  auto c = defineCsr("cycle", CN::CYCLE,    !mand, !imp,  0, wam, wam);
  c->setHypervisor(true);
  c = defineCsr("time",       CN::TIME,     !mand, !imp,  0, wam, wam);
  c->setHypervisor(true);
  c = defineCsr("instret",    CN::INSTRET,  !mand, !imp,  0, wam, wam);
  c->setHypervisor(true);

  c = defineCsr("cycleh",     CN::CYCLEH,   !mand, !imp, 0, wam, wam);
  c->setHypervisor(true);
  markHighLowPair(CN::CYCLEH, CN::CYCLE);

  c = defineCsr("timeh",      CN::TIMEH,    !mand, !imp, 0, wam, wam);
  c->setHypervisor(true);
  markHighLowPair(CN::TIMEH, CN::TIME);

  c = defineCsr("instreth",   CN::INSTRETH, !mand, !imp, 0, wam, wam);
  c->setHypervisor(true);
  markHighLowPair(CN::INSTRETH, CN::INSTRET);

  // Define hpmcounter3/hpmcounter3h to hpmcounter31/hpmcounter31h
  // as write-anything/read-zero (user can change that in the config
  // file).  Same for mhpmevent3/mhpmevent3h to mhpmevent3h/mhpmevent31h.
  for (unsigned i = 3; i <= 31; ++i)
    {
      CsrNumber csrNum = advance(CsrNumber::HPMCOUNTER3, i - 3);
      std::string name = "hpmcounter" + std::to_string(i);
      c = defineCsr(name, csrNum, !mand, !imp, 0, wam, wam);
      c->setHypervisor(true);

      // High register counterpart of mhpmcounter.
      name += "h";
      auto csrNumh = advance(CsrNumber::HPMCOUNTER3H, i - 3);
      c = defineCsr(std::move(name), csrNumh, !mand, !imp, 0, wam, wam);
      c->setHypervisor(true);
      markHighLowPair(csrNumh, csrNum);
    }

  // Quality of service
  URV mask = 0x0fff0fff;
  c = defineCsr("srmcfg", CN::SRMCFG, !mand, !imp, 0, mask, mask);
  c->setHypervisor(true);

  // add CSR fields
  addUserFields();
}


template <typename URV>
void
CsRegs<URV>::defineHypervisorRegs()
{
  bool mand = true;    // Mandatory.
  bool imp  = true;    // Implemented.
  URV  wam  = ~URV(0); // Write-all mask: all bits writeable.

  using Csrn = CsrNumber;

  Csr<URV>* csr = nullptr;

  URV reset = 0;
  URV mask = 0b000000000'1'1'1'00'111111'00'1'1'1'1'1'00000;
  if constexpr (sizeof(URV) == 8)
    reset = reset | (URV(2) << 32);  // VSXL = 2 (64-bits).
  URV pokeMask = mask;
    
  csr = defineCsr("hstatus",     Csrn::HSTATUS,     !mand, !imp, reset, mask, pokeMask);
  csr->setHypervisor(true);

  using EC = ExceptionCause;
  mask = ~((URV(1) << unsigned(EC::S_ENV_CALL))               |
	   (URV(1) << unsigned(EC::VS_ENV_CALL))              |
	   (URV(1) << unsigned(EC::M_ENV_CALL))               |
	   (URV(1) << unsigned(EC::DOUBLE_TRAP))              |
	   (URV(1) << unsigned(EC::INST_GUEST_PAGE_FAULT))    |
	   (URV(1) << unsigned(EC::LOAD_GUEST_PAGE_FAULT))    |
	   (URV(1) << unsigned(EC::VIRT_INST))                |
	   (URV(1) << unsigned(EC::STORE_GUEST_PAGE_FAULT)))  ;

  pokeMask = mask;
  csr = defineCsr("hedeleg",     Csrn::HEDELEG,     !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  if (rv32_)
    {
      csr = defineCsr("hedelegh",    Csrn::HEDELEGH,    !mand, !imp, 0, 0, 0);
      csr->setHypervisor(true);
      markHighLowPair(Csrn::HEDELEGH, Csrn::HEDELEG);
    }

  using IC = InterruptCause;

  // Bits 10 6 and 2 are writeable.
  mask = ((URV(1) << unsigned(IC::VS_SOFTWARE))  |
	  (URV(1) << unsigned(IC::VS_TIMER))     |
	  (URV(1) << unsigned(IC::VS_EXTERNAL))) ;

  pokeMask = mask;
  csr = defineCsr("hideleg",     Csrn::HIDELEG,     !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  pokeMask = mask = 0x1444;     // Bits SGEIP, VSEIP, VSTIP, and VSSIP writeable.
  csr = defineCsr("hie",         Csrn::HIE,         !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  mask = pokeMask = 0xffffffff;  // Only least sig 32 bits writable
  csr = defineCsr("hcounteren",  Csrn::HCOUNTEREN,  !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);
  pokeMask = mask = ~URV(1); // All bits writeable except bit 0
  csr = defineCsr("hgeie",       Csrn::HGEIE,       !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);
  csr = defineCsr("htval",       Csrn::HTVAL,       !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);

  mask = 0x4; // Bit VSSIP writeable
  pokeMask = 0x1444; // Bits SGEIP, VSEIP, VSTIP, and VSSIP pokeable.
  csr = defineCsr("hip",         Csrn::HIP,         !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  mask = pokeMask = 0x444; // Bits VSEIP, VSTIP, and VSSIP.
  csr = defineCsr("hvip",        Csrn::HVIP,        !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  csr = defineCsr("htinst",      Csrn::HTINST,      !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);
  pokeMask = mask = ~URV(1); // All bits writeable except bit 0
  csr = defineCsr("hgeip",       Csrn::HGEIP,       !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  URV henvMask = 0xfd;
  if constexpr (sizeof(URV) == 8)
    henvMask = 0xe8000003000000fd;
  csr = defineCsr("henvcfg",     Csrn::HENVCFG,     !mand, !imp, 0, henvMask, henvMask);
  csr->setHypervisor(true);

  if(rv32_)
    {
      henvMask = 0xe8000000;
      csr = defineCsr("henvcfgh",    Csrn::HENVCFGH,    !mand, !imp, 0, henvMask, henvMask);
      csr->setHypervisor(true);
      markHighLowPair(Csrn::HENVCFGH, Csrn::HENVCFG);
    }

  // Bits 30:29 (59:58 in rv64) are reserved so read-only-zero. Leas5 sig 2 bits also roz.
  mask = ~(URV(0x3) << 29);
  if constexpr (sizeof(URV) == 8)
    mask = ~(URV(0x3) << 58);
  mask = (mask >> 2) << 2;  // Least sig 2 bits read-only-zero.
  pokeMask = mask;

  csr = defineCsr("hgatp",       Csrn::HGATP,       !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);
  csr = defineCsr("htimedelta",  Csrn::HTIMEDELTA,  !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);
  csr = defineCsr("htimedeltah", Csrn::HTIMEDELTAH, !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); markHighLowPair(Csrn::HTIMEDELTAH, Csrn::HTIMEDELTA);

  // hcontext is an alias of mcontext.hcontext (bits 13:0). Bits above that are 0.
  // Tied to mcontext once that CSR is defined.
  URV hcontextMask = 0x3fff;
  if (not nameToNumber_.contains("hcontext"))
    csr = defineCsr("hcontext", Csrn::HCONTEXT, !mand, !imp, 0, hcontextMask, hcontextMask);
  else
    csr = findCsr(Csrn::HCONTEXT);
  csr->setWriteMask(hcontextMask);
  csr->setPokeMask(hcontextMask);
  csr->setReadMask(hcontextMask);
  csr->setHypervisor(true);

  // vsstatus
  //           S R        T T T M S M X  F  M  V  S M U S U M R S U
  //           D E        S W V X U P S  S  P  S  P P B P P I E I I
  //             S        R   M R M R       P     P I E I I E S E E
  //                                V               E   E E
  mask     = 0b0'00000000'0'0'0'1'1'0'00'11'00'11'1'0'0'1'0'0'0'1'0;
  URV val  = 0b0'00000000'0'0'0'0'0'0'00'00'00'00'0'0'0'0'0'0'0'0'0;
  pokeMask = mask | (URV(1) << (sizeof(URV)*8 - 1));  // Make SD pokable.
  pokeMask |= URV(3) << 15; // Make XS pokable.

  if (not rv32_)
    {
      val |= uint64_t(0b10) << 32;  // Value of UXL: uxlen=64
    }
  csr = defineCsr("vsstatus",    Csrn::VSSTATUS,    !mand, !imp, val, mask, pokeMask);
  csr->setHypervisor(true);

  mask = pokeMask = 0x2222;
  csr = defineCsr("vsie",        Csrn::VSIE,        !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);

  mask = ~URV(2);
  csr = defineCsr("vstvec",      Csrn::VSTVEC,      !mand, !imp, 0, mask, mask);
  csr->setHypervisor(true);
  csr = defineCsr("vsscratch",    Csrn::VSSCRATCH,   !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);
  mask = ~URV(1);  // Bit 0 of VSEPC is not writable.
  csr = defineCsr("vsepc",       Csrn::VSEPC,       !mand, !imp, 0, mask, mask);
  csr->setHypervisor(true);
  csr = defineCsr("vscause",     Csrn::VSCAUSE,     !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);
  csr = defineCsr("vstval",      Csrn::VSTVAL,      !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);

  mask = 0x2002;   // Only bit LCOF and SSIP is writeable
  pokeMask = 0x2222;
  csr = defineCsr("vsip",        Csrn::VSIP,        !mand, !imp, 0, mask, pokeMask);
  csr->setHypervisor(true);

  csr = defineCsr("vsatp",       Csrn::VSATP,       !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);
  csr = defineCsr("vstimecmp",  Csrn::VSTIMECMP,   !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true);
  if (rv32_)
    {
      csr = defineCsr("vstimecmph",  Csrn::VSTIMECMPH,   !mand, !imp, 0, wam, wam);
      if (csr)
	{
	  csr->setHypervisor(true);
          markHighLowPair(Csrn::VSTIMECMPH, Csrn::VSTIMECMP);
	}
    }

  // Virtual supervisor control transfer records control (Smctr/Ssctr+H). Independent storage
  // (not tied to mctrctl/sctrctl) -- vsctrctl has no M or MTE bit at all (smctr.adoc L132-140);
  // its implemented-ness is additionally gated on hyperEnabled_, set in
  // CsRegs::updateCtrImplemented (called from both enableSmctr and enableSsctr).
  // LCOFIFRZ (bit 12) is deliberately excluded from this base mask -- like mctrctl/
  // sctrctl, it is only meaningful together with Sscofpmf and is toggled on/off by
  // enableSscofpmf's {MCTRCTL, SCTRCTL, VSCTRCTL} loop, not hardwired on here
  // (smctr.adoc L170: vsctrctl's optional fields must match sctrctl's).
  {
    URV vsctrctlMask = 0x00000983;
    if constexpr (sizeof(URV) == 8)
      vsctrctlMask = 0x0000ff3e00000983ULL;
    csr = defineCsr("vsctrctl", Csrn::VSCTRCTL, !mand, !imp, 0, vsctrctlMask, vsctrctlMask);
    csr->setHypervisor(true);
  }


  // additional machine CSRs
  csr = defineCsr("mtval2",      Csrn::MTVAL2,      !mand, !imp, 0, wam, wam);
  csr = defineCsr("mtinst",      Csrn::MTINST,      !mand, !imp, 0, wam, wam);

  // In MIP bits corresponding to SGEIP/VSEIP/VSTIP/VSSIP are pokeable.
  auto& mip = regs_.at(size_t(Csrn::MIP));
  mip.setPokeMask(mip.getPokeMask() | 0x1444);
  mip.setWriteMask(mip.getWriteMask() | 0x4);  // Bit VSSIP is writeable.

  // In MIE bits corresponding to SGEIP/VSEIP/VSTIP/VSSIP are pokeable/writeable.
  auto& mie = regs_.at(size_t(Csrn::MIE));
  mie.setPokeMask(mie.getPokeMask() | 0x1444);
  mie.setWriteMask(mie.getWriteMask() | 0x1444);

  addHypervisorFields();
}


template <typename URV>
void
CsRegs<URV>::defineDebugRegs()
{
  bool mand = true; // Mandatory.
  bool imp = true;  // Implemented.
  URV wam = ~URV(0);  // Write-all mask: all bits writeable.

  using Csrn = CsrNumber;

  // Debug/Trace registers.
  // scontext.data is bits 31:0 (debug spec 5.7.8). Bits above that are 0.
  URV scontextMask = URV(0xffffffff);
  auto scontext = defineCsr("scontext", Csrn::SCONTEXT, !mand, !imp, 0, scontextMask, scontextMask);
  scontext->setReadMask(scontextMask);
  // Optional 0.13 alias of scontext. Off unless enable_mscontext is set.
  auto mscontext = defineCsr("mscontext", Csrn::MSCONTEXT, !mand, !imp, 0, scontextMask, scontextMask);
  mscontext->setReadMask(scontextMask);
  defineCsr("tselect",   Csrn::TSELECT,   !mand, !imp,  0, wam, wam);
  defineCsr("tdata1",    Csrn::TDATA1,    !mand, !imp,  0, wam, wam);
  defineCsr("tdata2",    Csrn::TDATA2,    !mand, !imp,  0, wam, wam);
  defineCsr("tdata3",    Csrn::TDATA3,    !mand, !imp,  0, wam, wam);

  URV mask = 0x100ffff;   // Only least sig bit of version is writeable.
  URV reset = 0x10087d;   // Version 1, Tmext/Legacy/Custom types are not supported.
  defineCsr("tinfo",    Csrn::TINFO,    !mand, !imp,  reset, mask, mask);

  mask = 0x88;   // Only MPTE and MTE bits writable.
  defineCsr("tcontrol", Csrn::TCONTROL, !mand, !imp, 0, mask, mask);

  // mcontext.hcontext is bits 13:0 (debug spec 5.7.9). hcontext aliases that field.
  URV hcontextMask = 0x3fff;
  auto mcontext = defineCsr("mcontext", Csrn::MCONTEXT, !mand, !imp, 0, hcontextMask, hcontextMask);
  mcontext->setReadMask(hcontextMask);
  if (not nameToNumber_.contains("hcontext"))
    {
      auto hcontext = defineCsr("hcontext", Csrn::HCONTEXT, !mand, !imp, 0, hcontextMask, hcontextMask);
      hcontext->setReadMask(hcontextMask);
    }
  updateHcontext();

  // Define triggers.
  unsigned triggerCount = 4;  // FIXME: why 4?
  triggers_ = Triggers<URV>(triggerCount);

  // Debug mode registers.
  URV dcsrVal = 0x40000003;
  URV dcsrMask = 0x00008e04;
  URV dcsrPokeMask = dcsrMask | 0x1ef; // Cause field modifiable
  defineCsr("dcsr", Csrn::DCSR, !mand, imp, dcsrVal, dcsrMask, dcsrPokeMask);

  // Least sig bit of dpc is not writeable.
  URV dpcMask = ~URV(1);
  defineCsr("dpc", CsrNumber::DPC, !mand, imp, 0, dpcMask, dpcMask);

  defineCsr("dscratch0", CsrNumber::DSCRATCH0, !mand, !imp, 0, wam, wam);
  defineCsr("dscratch1", CsrNumber::DSCRATCH1, !mand, !imp, 0, wam, wam);

  // Add CSR fields.
  addDebugFields();
}


template <typename URV>
void
CsRegs<URV>::defineVectorRegs()
{
  bool mand = true;  // Mndatory
  bool imp = true;   // Implemented

  uint64_t mask = ~URV(0);
  defineCsr("vstart", CsrNumber::VSTART, !mand, !imp, 0, mask, mask);  // All bits pokable.
  defineCsr("vxsat",  CsrNumber::VXSAT,  !mand, !imp, 0, 1, 1);  // 1 bit
  defineCsr("vxrm",   CsrNumber::VXRM,   !mand, !imp, 0, 3, 3);  // 2 bits
  defineCsr("vcsr",   CsrNumber::VCSR,   !mand, !imp, 0, 7, 7);  // 3 bits
  URV pokeMask = ~URV(0);
  defineCsr("vl",     CsrNumber::VL,     !mand, !imp, 0, 0, pokeMask);

  mask = 0x800000ff;
  if (not rv32_)
    mask = 0x80000000000000ffL;
  defineCsr("vtype",  CsrNumber::VTYPE,  !mand, !imp, mask & ~URV(0xff), mask, mask);

  defineCsr("vlenb",  CsrNumber::VLENB,  !mand, !imp, 0, 0, 0);

  // Zvt matrix type CSR: read-only to software. Pokeable fields: tm (23:10),
  // tk (7:5), and mtwiden (1:0).
  defineCsr("mtype",  CsrNumber::MTYPE,  !mand, !imp, 0, 0, URV(0xfffce3));

  // add CSR fields
  addVectorFields();
}


template <typename URV>
void
CsRegs<URV>::defineFpRegs()
{
  bool mand = true;  // Mndatory
  bool imp = true;   // Implemented

  // User Floating-Point CSRs
  URV wam = ~URV(0);  // Write-all mask: all bits writeable.
  defineCsr("fflags",   CsrNumber::FFLAGS,   !mand, !imp, 0, wam, wam);
  defineCsr("frm",      CsrNumber::FRM,      !mand, !imp, 0, wam, wam);
  defineCsr("fcsr",     CsrNumber::FCSR,     !mand, !imp, 0, 0xff, 0xff);

  // add FP fields
  addFpFields();
}


template <typename URV>
void
CsRegs<URV>::defineAiaRegs()
{
  bool mand = true;  // Mndatory
  bool imp = true;   // Implemented
  URV wam = ~URV(0);  // Write-all mask: all bits writeable.

  // Advanced interrupt archtecture CSRs
  using CN = CsrNumber;

  auto csr = defineCsr("miselect",   CN::MISELECT,   !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  csr = defineCsr("mireg",      CN::MIREG,      !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  csr = defineCsr("mireg2",     CN::MIREG2,     !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  csr = defineCsr("mireg3",     CN::MIREG3,     !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  // mireg4: Smnip miconfig (and reserved at other miselect values).
  csr = defineCsr("mireg4",     CN::MIREG4,     !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  // mireg5/mireg6: Smcsrind alias registers. Reserved (illegal) at ACLIC
  // selectors 0x1000-0x10FF (only mireg/2/3/4 are defined there).
  csr = defineCsr("mireg5",     CN::MIREG5,     !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  csr = defineCsr("mireg6",     CN::MIREG6,     !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  csr = defineCsr("mtopei",     CN::MTOPEI,     !mand, !imp, 0, wam, wam);
  csr->markAia(true);

  csr = defineCsr("mtopi",      CN::MTOPI,      !mand, !imp, 0, wam, wam);
  csr->markAia(true);
  
  URV mask = 0b10'0010'0000'0010;  // Bits 13, 9, and 1 (LCOFI, SEI, SSI).
  csr = defineCsr("mvien",      CN::MVIEN,      !mand, !imp, 0, mask, mask);
  csr->markAia(true);

  csr = defineCsr("mvip",       CN::MVIP,       !mand, !imp, 0, mask, mask);
  csr->markAia(true);

  csr = defineCsr("siselect",   CN::SISELECT,   !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  csr = defineCsr("sireg",      CN::SIREG,      !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  csr = defineCsr("sireg2",     CN::SIREG2,     !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  csr = defineCsr("sireg3",     CN::SIREG3,     !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  // sireg4: Smnip/Ssnip siconfig (subset alias of miconfig).
  csr = defineCsr("sireg4",     CN::SIREG4,     !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  // sireg5/sireg6: Sscsrind alias registers. Reserved (illegal) at ACLIC
  // selectors 0x1000-0x10FF (only sireg/2/3/4 are defined there).
  csr = defineCsr("sireg5",     CN::SIREG5,     !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  csr = defineCsr("sireg6",     CN::SIREG6,     !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  csr = defineCsr("stopei",     CN::STOPEI,     !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  csr = defineCsr("stopi",      CN::STOPI,      !mand, !imp, 0, wam, wam);
  csr->setMapsToVirtual(true); csr->markAia(true);

  mask = 1 << 13; // Bits 0 to 12 are reserved. We only make bit 13 writable by default (13)
  csr = defineCsr("hvien",      CN::HVIEN,      !mand, !imp, 0, mask, mask);
  csr->setHypervisor(true); csr->markAia(true);

  mask = 0x4fff'03ff; // Bits 0-9, 16-27, and 30.
  csr = defineCsr("hvictl",     CN::HVICTL,     !mand, !imp, 0, mask, mask);
  csr->setHypervisor(true); csr->markAia(true);

  // Priority numbers for interrupts 0, 4 and 8 (bytes 0, 2, 4) are reserved and read as
  // zero (AIA VSLevel.adoc hviprio1 format). On RV32 bytes 0-3 are in hviprio1 and bytes
  // 4-7 in hviprio1h.
  URV hviprio1Mask = (sizeof(URV) == 8) ? URV(0xffffff00ff00ff00ULL) : URV(0xff00ff00);
  csr = defineCsr("hviprio1",   CN::HVIPRIO1,   !mand, !imp, 0, hviprio1Mask, hviprio1Mask);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("hviprio2",   CN::HVIPRIO2,   !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vsiselect",  CN::VSISELECT,  !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vsireg",     CN::VSIREG,     !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  // vsireg2..vsireg6: Sscsrind hypervisor indirect alias registers. Required so
  // that VS/VU direct access raises a virtual-instruction exception (per the
  // Sscsrind/Smcdeleg rules) rather than illegal-instruction from an undefined CSR.
  csr = defineCsr("vsireg2",    CN::VSIREG2,    !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vsireg3",    CN::VSIREG3,    !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vsireg4",    CN::VSIREG4,    !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vsireg5",    CN::VSIREG5,    !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vsireg6",    CN::VSIREG6,    !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vstopei",    CN::VSTOPEI,    !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  csr = defineCsr("vstopi",     CN::VSTOPI,     !mand, !imp, 0, wam, wam);
  csr->setHypervisor(true); csr->markAia(true);

  // High halves (interrupts 32-63). No interrupt above 31 is implemented: midelegh,
  // mvienh and hvienh are read-only zero, so sieh/siph and vsieh/vsiph must be too. The
  // interrupt logic uses only the low 32 bits of mip/mie, so mieh, miph and mviph (whose
  // bits are read-only zero where mvien is zero) are read-only zero as well.
  if (sizeof(URV) == 4)
    {
      csr = defineCsr("midelegh", CN::MIDELEGH, !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::MIDELEGH, CN::MIDELEG);
      csr->markAia(true);

      csr = defineCsr("mieh",     CN::MIEH,     !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::MIEH, CN::MIE);
      csr->markAia(true);

      csr = defineCsr("mvienh",   CN::MVIENH,   !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::MVIENH, CN::MVIEN);
      csr->markAia(true);

      csr = defineCsr("mviph",    CN::MVIPH,    !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::MVIPH, CN::MVIP);
      csr->markAia(true);

      csr = defineCsr("miph",     CN::MIPH,     !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::MIPH, CN::MIP);
      csr->markAia(true);

      csr = defineCsr("sieh",     CN::SIEH,     !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::SIEH, CN::SIE);
      csr->markAia(true);
      csr->setMapsToVirtual(true);

      csr = defineCsr("siph",     CN::SIPH,     !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::SIPH, CN::SIP);
      csr->markAia(true);
      csr->setMapsToVirtual(true);

      csr = defineCsr("hidelegh", CN::HIDELEGH, !mand, !imp, 0, wam, wam);
      markHighLowPair(CN::HIDELEGH, CN::HIDELEG);
      csr->markAia(true);
      csr->setHypervisor(true);

      csr = defineCsr("hvienh",   CN::HVIENH,   !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::HVIENH, CN::HVIEN);
      csr->markAia(true);
      csr->setHypervisor(true);

      csr = defineCsr("hviph",    CN::HVIPH,    !mand, !imp, 0, wam, wam);
      markHighLowPair(CN::HVIPH, CN::HVIP);
      csr->markAia(true);
      csr->setHypervisor(true);

      csr = defineCsr("hviprio1h",CN::HVIPRIO1H,!mand, !imp, 0, 0xffffff00, 0xffffff00);
      markHighLowPair(CN::HVIPRIO1H, CN::HVIPRIO1);
      csr->markAia(true);
      csr->setHypervisor(true);

      csr = defineCsr("hviprio2h",CN::HVIPRIO2H,!mand, !imp, 0, wam, wam);
      markHighLowPair(CN::HVIPRIO2H, CN::HVIPRIO2);
      csr->markAia(true);
      csr->setHypervisor(true);

      csr = defineCsr("vsieh",    CN::VSIEH,    !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::VSIEH, CN::VSIE);
      csr->markAia(true);
      csr->setHypervisor(true);

      csr = defineCsr("vsiph",    CN::VSIPH,    !mand, !imp, 0, 0, 0);
      markHighLowPair(CN::VSIPH, CN::VSIP);
      csr->markAia(true);
      csr->setHypervisor(true);
    }

  addAiaFields();
}


template <typename URV>
void
CsRegs<URV>::defineStateEnableRegs()
{
  bool mand = true;  // Mndatory
  bool imp = true;   // Implemented

  using enum CsrNumber;

  // Default: none of the sstateen CSRs are writable.
  defineCsr("sstateen0", SSTATEEN0,  !mand, !imp, 0, 0, 0);
  defineCsr("sstateen1", SSTATEEN1,  !mand, !imp, 0, 0, 0);
  defineCsr("sstateen2", SSTATEEN2,  !mand, !imp, 0, 0, 0);
  defineCsr("sstateen3", SSTATEEN3,  !mand, !imp, 0, 0, 0);

  URV mask = 0;  // Default: nothing writable.

  if constexpr (sizeof(URV) == 8)
    mask = uint64_t(0b11011110111) << 53;  // Bits 63:53

  defineCsr("mstateen0", MSTATEEN0,  !mand, !imp, 0, mask, mask);
  defineCsr("mstateen1", MSTATEEN1,  !mand, !imp, 0, 0, 0);
  defineCsr("mstateen2", MSTATEEN2,  !mand, !imp, 0, 0, 0);
  defineCsr("mstateen3", MSTATEEN3,  !mand, !imp, 0, 0, 0);

  defineCsr("hstateen0", HSTATEEN0,  !mand, !imp, 0, mask, mask)->setHypervisor(true);
  defineCsr("hstateen1", HSTATEEN1,  !mand, !imp, 0, 0, 0)->setHypervisor(true);
  defineCsr("hstateen2", HSTATEEN2,  !mand, !imp, 0, 0, 0)->setHypervisor(true);
  defineCsr("hstateen3", HSTATEEN3,  !mand, !imp, 0, 0, 0)->setHypervisor(true);

  if (sizeof(URV) == 4)
    {
      mask = URV(0b11011111111) << 21;   // 31:21
      defineCsr("mstateen0h", MSTATEEN0H,  !mand, !imp, 0, mask, mask);
      defineCsr("mstateen1h", MSTATEEN1H,  !mand, !imp, 0, 0, 0);
      defineCsr("mstateen2h", MSTATEEN2H,  !mand, !imp, 0, 0, 0);
      defineCsr("mstateen3h", MSTATEEN3H,  !mand, !imp, 0, 0, 0);

      defineCsr("hstateen0h", HSTATEEN0H,  !mand, !imp, 0, mask, mask)->setHypervisor(true);
      defineCsr("hstateen1h", HSTATEEN1H,  !mand, !imp, 0, 0, 0)->setHypervisor(true);
      defineCsr("hstateen2h", HSTATEEN2H,  !mand, !imp, 0, 0, 0)->setHypervisor(true);
      defineCsr("hstateen3h", HSTATEEN3H,  !mand, !imp, 0, 0, 0)->setHypervisor(true);

      // Pair low and high halves so that read64 returns all 64 bits (e.g. bit 60,
      // CSRIND, of HSTATEEN0 is in HSTATEEN0H).
      for (unsigned i = 0; i < 4; ++i)
        {
          markHighLowPair(advance(MSTATEEN0H, i), advance(MSTATEEN0, i));
          markHighLowPair(advance(HSTATEEN0H, i), advance(HSTATEEN0, i));
        }
    }
}


template <typename URV>
void
CsRegs<URV>::defineEntropyReg()
{
  using CN = CsrNumber;

  bool imp = false;
  bool mand = false;

  uint32_t rom = 0;
  uint32_t pokeMask = 0xc000ffff;

  // Entropy source
  auto csr = defineCsr("seed", CN::SEED, mand, imp, 0, rom, pokeMask);
  csr->setHypervisor(true);
  setCsrFields(CsrNumber::SEED, {{"ENTROPY", 16}, {"CUSTOM", 8},{"RSVD", 6},
    {"OPST",2},{"ZERO",32}});
}


template <typename URV>
void
CsRegs<URV>::definePmaRegs()
{
  using CN = CsrNumber;

  bool imp = true;
  bool mand = true;

  pmacfgVals_.resize(64);
  pmamaskVals_.resize(64);

  uint64_t reset = 0x7, mask = 0xfc0ffffffffff1ff;
  uint64_t pokeMask = ~(uint64_t(0x3f) << 52);   // Bits 52 to 57 are read only zero

  for (unsigned i = 0; i < 16; ++i)
    {
      std::string name = std::string("pmacfg") + std::to_string(i);
      CN num = advance(CN::PMACFG0, i);
      auto csr = defineCsr(name, num, !mand, !imp, reset, mask, pokeMask);
      if constexpr(sizeof(URV) == 8)
        csr->tie(&pmacfgVals_.at(i));
    }

  reset = 0;
  mask = pokeMask = 0x000ffffffffff000;  // Bits 52:12 writable.
  for (unsigned i = 0; i < 16; ++i)
    {
      std::string name = std::string("pmamask") + std::to_string(i);
      CN num = advance(CN::PMAMASK0, i);
      auto csr = defineCsr(name, num, !mand, !imp, reset, mask, pokeMask);
      if constexpr(sizeof(URV) == 8)
        csr->tie(&pmamaskVals_.at(i));
    }
}


template <typename URV>
void
CsRegs<URV>::defineSteeRegs()
{
  bool imp = false;
  bool mand = false;
  uint64_t reset = 0, mask = 0x1, pokeMask = 0x1;
  defineCsr("c_matp", CsrNumber::C_MATP, !mand, !imp, reset, mask, pokeMask);
  setCsrFields(CsrNumber::C_MATP,
    {{"SWID", 1}, {"Zero", 63}});
}


template <typename URV>
void
CsRegs<URV>::defineSsRegs()
{
  using CN = CsrNumber;
  bool imp = true;
  bool mand = true;
  uint64_t reset = 0, mask = ~URV(sizeof(URV) - 1);
  defineCsr("ssp", CN::SSP, !mand, !imp, reset, mask, mask);
}


template <typename URV>
void
CsRegs<URV>::defineAclicRegs()
{
  using CN = CsrNumber;
  bool imp = true;
  bool mand = true;
  uint64_t reset = 0;

  // ACLIC threshold CSRs (Smnip/Ssnip).  Spec §Smnip: iprio field is IPRIOLEN+1
  // bits (9-bit max).  The 0x1FF default mask is narrowed in attachAclic to
  // match the configured ipriolen.
  uint64_t threshMask = 0x1FF;
  defineCsr("mithreshold", CN::MITHRESHOLD, !mand, !imp, reset, threshMask, threshMask);
  defineCsr("sithreshold", CN::SITHRESHOLD, !mand, !imp, reset, threshMask, threshMask);

  // ACLIC interrupt status CSRs (Smnip/Ssnip).
  // mistatus layout per Smnip spec:
  //   [29:28] mpp (alias of mstatus.mpp)
  //   [27]    mpie (alias of mstatus.mpie)
  //   [26]    mpelp (alias of mstatus.mpelp, when Smdbltrp present)
  //   [20:19] VS, [18:17] FS (aliases of mstatus)
  //   [16:8]  pithreshprio (9-bit, previous mithreshold.iprio)
  //   [7]     psppush, [6] sppush (when Smcsps)
  //   [0]     mie (alias of mstatus.mie)
  // The pithreshprio + sppush/psppush bits are owned by mistatus; mirrored
  // mstatus fields are read/written through to mstatus by the read/write
  // handlers in CsRegs::peek/write.
  URV mistatusMask = (URV(0x1FF) << 8) | (URV(3) << 6) | URV(1);
  mistatusMask |= (URV(3) << 28) | (URV(1) << 27) | (URV(1) << 26)
                | (URV(3) << 19) | (URV(3) << 17);
  defineCsr("mistatus",    CN::MISTATUS,    !mand, !imp, reset, mistatusMask, mistatusMask);
  URV sistatusMask = (URV(0x1FF) << 8) | (URV(3) << 6) | URV(1);
  sistatusMask |= (URV(1) << 28) | (URV(1) << 27) | (URV(1) << 26)
                | (URV(3) << 19) | (URV(3) << 17);
  defineCsr("sistatus",    CN::SISTATUS,    !mand, !imp, reset, sistatusMask, sistatusMask);

  // ACLIC top-signed-interrupt CSRs (Smidctrl/Ssidctrl).
  // mtopsi/stopsi: {SIID[XLEN-1:16], IPRIO[8:0]}.  RO from CSR layer (the value is
  // computed dynamically from Aclic state in Phase 3 read handlers).
  defineCsr("mtopsi",      CN::MTOPSI,      !mand, !imp, reset, URV(0), URV(0));
  defineCsr("stopsi",      CN::STOPSI,      !mand, !imp, reset, URV(0), URV(0));

  // ACLIC conditional stack pointer CSRs (Smcsps/Sscsps).
  // The spec defines three WARL fields: PPUSH(bit 0), PUSH(bit 1),
  // SP[XLEN-1:2](bits XLEN-1:2).  The whole register is WARL; all bits
  // are writable.  Registered not-implemented; enabled by enableSmcsps/enableSscsps.
  defineCsr("mspcs", CN::MSPCS, !mand, !imp, reset, ~URV(0), ~URV(0));
  defineCsr("sspcs", CN::SSPCS, !mand, !imp, reset, ~URV(0), ~URV(0));

  // ACLIC interrupt jump-table base CSRs (Smijt/Ssijt).  Spec §Smijt/Smehv:
  //   [XLEN-1:6] BASE   (WARL, ≥64-byte aligned)
  //   [2]        EHV    (WARL when Smehv/Ssehv implemented; otherwise reserved)
  //   [1:0]      SHAMT  (WARL)
  URV ijtMask  = ~URV(0x3F) | URV(0x7);  // BASE bits + SHAMT[1:0] + EHV[2]
  defineCsr("mijt",  CN::MIJT,  !mand, !imp, reset, ijtMask,  ijtMask);
  defineCsr("sijt",  CN::SIJT,  !mand, !imp, reset, ijtMask,  ijtMask);
}


template <typename URV>
void
CsRegs<URV>::defineSmcntrpmfRegs()
{
  using enum CsrNumber;

  bool mand = true;  // Mandatory.
  bool imp = true;   // Implemented.
  
  URV reset = 0;
  URV mask = 0x7c000000;   // Top 32 bits

  if constexpr (sizeof(URV) == 8)
    {
      mask = mask << 32;
      defineCsr("minstretcfg",  MINSTRETCFG,  !mand, !imp, reset, mask, mask);
      defineCsr("mcyclecfg",    MCYCLECFG,    !mand, !imp, reset, mask, mask);
    }
  else
    {
      defineCsr("minstretcfgh", MINSTRETCFGH, !mand, !imp, reset, mask, mask);
      defineCsr("mcyclecfgh",   MCYCLECFGH,   !mand, !imp, reset, mask, mask);

      auto mlow = 0;
      defineCsr("minstretcfg",  MINSTRETCFG,  !mand, !imp, reset, mlow, mlow);
      defineCsr("mcyclecfg",    MCYCLECFG,    !mand, !imp, reset, mlow, mlow);

      markHighLowPair(MINSTRETCFGH, MINSTRETCFG);
      markHighLowPair(MCYCLECFGH,   MCYCLECFG);
    }
}


template <typename URV>
bool
CsRegs<URV>::peek(CsrNumber num, URV& value, bool virtMode) const
{
  using CN = CsrNumber;

  auto csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;
  num = csr->getNumber();  // CSR may have been remapped from S to VS

  if (num >= CN::TDATA1 and num <= CN::TINFO)
    return peekTrigger(num, PrivilegeMode::Machine, value);

  if (num == CN::FFLAGS or num == CN::FRM)
    {
      auto fcsr = getImplementedCsr(CN::FCSR);
      if (not fcsr)
        return false;
      value = fcsr->read();
      if (num == CN::FFLAGS)
        value = FcsrFields{value}.bits_.FFLAGS;
      else
        value = FcsrFields{value}.bits_.FRM;
      return true;
    }

  if (num == CN::MTOPEI)
    {
      if (aclic_) {
	unsigned prio = 0;
	unsigned id = aclic_->topInterrupt(true, &prio, /*ignoreThreshold=*/true);
	value = URV(prio) | (URV(id) << 16);
	return true;
      }
      if (not imsic_)
	return false;
      value = imsic_->machineTopId();
      value |= value << 16;  // Bits 26:16 same as bits 10:0 as required by spec.
      return true;
    }
  if (num == CN::STOPEI)
    {
      if (aclic_) {
	unsigned prio = 0;
	unsigned id = aclic_->topInterrupt(false, &prio, /*ignoreThreshold=*/true);
	value = URV(prio) | (URV(id) << 16);
	return true;
      }
      if (not imsic_)
	return false;
      value = imsic_->supervisorTopId();
      value |= value << 16;  // Bits 26:16 same as bits 10:0 as required by spec.
      return true;
    }
  if (num == CN::VSTOPEI)
    {
      if (not imsic_)
	return false;
      const auto& hs = regs_.at(size_t(CsrNumber::HSTATUS));
      URV hsVal = hs.read();
      HstatusFields<URV> hsf(hsVal);
      unsigned vgein = hsf.bits_.VGEIN;
      if (not vgein or vgein >= imsic_->guestCount())
	return false;
      value = imsic_->guestTopId(vgein);
      value |= value << 16;  // Bits 26:16 same as bits 10;0 as required by spec.
      return true;
    }

  if (num == CsrNumber::MTOPI or num == CsrNumber::STOPI or
      num == CsrNumber::VSTOPI)
    {
      [[maybe_unused]] bool hvi = false;
      return readTopi(num, value, virtMode, hvi);
    }

  if (num == CN::MIREG)
    return readMireg(value, virtMode);
  if (num == CN::MIREG2)
    return readMireg2(value, virtMode);
  if (num == CN::MIREG3)
    return readMireg3(value, virtMode);
  if (num == CN::MIREG4)
    return readMireg4(value, virtMode);
  if (num == CN::MIREG5)
    return readMireg5(value, virtMode);
  if (num == CN::MIREG6)
    return readMireg6(value, virtMode);

  auto pm = PrivilegeMode::Machine;
  if (num == CN::SIREG)
    return readSireg(value, pm, virtMode);
  if (num == CN::SIREG2)
    return readSireg2(value, pm, virtMode);
  if (num == CN::SIREG3)
    return readSireg3(value, pm, virtMode);
  if (num == CN::SIREG4)
    return readSireg4(value, pm, virtMode);
  if (num == CN::SIREG5)
    return readSireg5(value, pm, virtMode);
  if (num == CN::SIREG6)
    return readSireg6(value, pm, virtMode);

  if (num == CN::VSIREG)
    return readVsireg(value, pm, virtMode);
  if (num == CN::VSIREG2)
    return readVsireg2(value, pm, virtMode);
  if (num == CN::VSIREG3)
    return readVsireg3(value, pm, virtMode);
  if (num == CN::VSIREG4)
    return readVsireg4(value, pm, virtMode);
  if (num == CN::VSIREG5)
    return readVsireg5(value, pm, virtMode);
  if (num == CN::VSIREG6)
    return readVsireg6(value, pm, virtMode);

  if (num == CN::SIP)
    return readSip(value);
  if (num == CN::SIE)
    return readSie(value);
  if (num == CN::VSIP)
    return readVsip(value);
  if (num == CN::MVIP)
    return readMvip(value);
  if (num == CN::HIP)
    return readHip(value);
  if (num == CN::MIP)
    {
      // MIP.SEIP is not in MIP's storage: the software-writable bit is MVIP's
      // and the external level is not stored at all.
      value = effectiveMip();
      return true;
    }

  value = csr->read();

  if (virtMode and (num == CN::TIME or num == CN::TIMEH))
    value = adjustTimeValue(num, value, virtMode);  // In virt mode, time is time + htimedelta.
  else if (num >= CN::PMPADDR0 and num <= CN::PMPADDR63)
    value = adjustPmpValue(num, value);
  else if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    value = adjustSstateenValue(num, value, virtMode);
  else if ((num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3) or
           (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H))
    value = adjustHstateenValue(num, value);
  else if (num == CN::SCOUNTOVF)
    value = adjustScountovfValue(value, virtMode);

  return true;
}
  

template <typename URV>
bool
CsRegs<URV>::poke(CsrNumber num, URV value, bool virtMode)
{
  using CN = CsrNumber;

  Csr<URV>* csr = getImplementedCsr(num, virtMode);
  if (not csr)
    return false;

  if (isPmpaddrLocked(num))
    return true;  // Writing a locked PMPADDR register has no effect.

  if (num >= CN::TDATA1 and num <= CN::TINFO)
    return pokeTrigger(num, value);

  if (num == CN::SIP)
    return writeSip(value, false);
  if (num == CN::SIE)
    return writeSie(value, false);
  if (aiaEnabled_ and num == CN::MIP)
    {
      if (updateVirtInterrupt(value, true))
        {
          hyperPoke(csr);  // Reflect MIP on HIP
          return true;
        }
      return false;
    }

  if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    return writeSstateen(num, value, false);

  if ((num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3) or
      (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H))
    return writeHstateen(num, value, false);

  if (num == CN::MSTATUS or num == CN::SSTATUS or num == CN::VSSTATUS)
    {
      value &= csr->getPokeMask() & csr->getReadMask();
      value = legalizeMstatus(value);
      csr->poke(value);
      return true;
    }

  if (num == CN::MISA)
    {
      value = legalizeMisa(csr, value);
      csr->pokeNoMask(value);
      return true;
    }

  if (num == CN::MIREG)    return writeMireg (num, value, false);
  if (num == CN::MIREG2)   return writeMireg2(num, value, false);
  if (num == CN::MIREG3)   return writeMireg3(num, value, false);
  if (num == CN::MIREG4)   return writeMireg4(num, value, false);
  if (num == CN::MIREG5)   return writeMireg5(num, value, false);
  if (num == CN::MIREG6)   return writeMireg6(num, value, false);

  auto mode = PrivilegeMode::Machine;

  if (num == CN::SIREG)    return writeSireg (num, mode, virtMode_, value, false);
  if (num == CN::SIREG2)   return writeSireg2(num, mode, virtMode_, value, false);
  if (num == CN::SIREG3)   return writeSireg3(num, mode, virtMode_, value, false);
  if (num == CN::SIREG4)   return writeSireg4(num, mode, virtMode_, value, false);
  if (num == CN::SIREG5)   return writeSireg5(num, mode, virtMode_, value, false);
  if (num == CN::SIREG6)   return writeSireg6(num, mode, virtMode_, value, false);

  if (num == CN::VSIREG)   return writeVsireg (num, mode, virtMode_, value, false);
  if (num == CN::VSIREG2)  return writeVsireg2(num, mode, virtMode_, value, false);
  if (num == CN::VSIREG3)  return writeVsireg3(num, mode, virtMode_, value, false);
  if (num == CN::VSIREG4)  return writeVsireg4(num, mode, virtMode_, value, false);
  if (num == CN::VSIREG5)  return writeVsireg5(num, mode, virtMode_, value, false);
  if (num == CN::VSIREG6)  return writeVsireg6(num, mode, virtMode_, value, false);

  if (num == CN::MSECCFG)  return writeMseccfg(num, value, false);

  if (num == CN::MTOPEI)   return writeMtopei();
  if (num == CN::STOPEI)   return writeStopei();
  if (num == CN::VSTOPEI)  return writeVstopei();

  if (num == CN::MTOPSI)   return writeTopsi(/*isMachine=*/true, value);
  if (num == CN::STOPSI)   return writeTopsi(/*isMachine=*/false, value);

  auto prev = peek(num);

  if (num >= CN::PMPCFG0 and num <= CN::PMPCFG15)
    value = pmpMgr_.legalizePmpcfg(prev, value);
  else if (num >= CN::PMACFG0 and num <= CN::PMACFG15)
    value = URV(pmaMgr_.legalizePmacfg(prev, value));
  else if (num == CN::SRMCFG)
    value = legalizeSrmcfg(csr, prev, value);
  else if (num == CN::DCSR)
    value = legalizeDcsr(prev, value, csr->getPokeMask());
  // else if (num == CN::MNSTATUS)  Nothing to do in poke
  else if (num == CN::TSELECT)
    {
      if (value >= triggers_.size())
	return true; // New value out of bounds. Preserve old.
    }

  csr->poke(value);

  if (num == CN::MENVCFG or num == CN::MENVCFGH)
    {
      bool stce = menvcfgStce();
      enableHenvcfgStce(stce); // MENVCFG.STCE off makes HENVCFG.STCE read-only zero.

      bool pbmte = menvcfgPbmte();
      enableHenvcfgPbmte(pbmte);

      bool adue = menvcfgAdue();
      enableHenvcfgAdue(adue);

      enableSdt(menvcfgDte()); // MENVCFG.DTE off makes SDT and HENVCFG.DTE read-only zero.
      updateMtval2();
    }
  else if ((num >= CN::MHPMEVENT3 and num <= CN::MHPMEVENT31) or
           (num >= CN::MHPMEVENT3H and num <= CN::MHPMEVENT31H))
    {
      updateCounterControl(num);
      if (cofEnabled_ and superEnabled_)
        {
          if (not rv32_ or (rv32_ and num >= CN::MHPMEVENT3H and num <= CN::MHPMEVENT31H))
            {
              updateScountovfValue(num);

              // Support test-bench: signal overflow if OF bits transitions form 0 to 1.
              unsigned ix = 8*sizeof(URV) - 1;  // Index of MHPMEVENT.OF bit.
              if (((prev >> ix) & 1) == 0 and ((value >> ix) & 1) == 1)
                {
                  auto mip = this->findCsr(CsrNumber::MIP);
                  if (mip)
                    {
                      URV newVal = mip->read() | (1 << URV(InterruptCause::LCOF));
                      mip->poke(newVal);
                    }
                }
            }
        }
    }
  else if (num == CN::FFLAGS or num == CN::FRM or num == CN::FCSR)
    updateFcsrGroupForPoke(num, value);   // fflags and frm are parts of fcsr
  else if (num == CN::VXSAT or num == CN::VXRM or num == CN::VCSR)
    updateVcsrGroupForPoke(num, value); // fflags and frm are parts of fcsr
  else if (num == CN::MCOUNTEREN or num == CN::SCOUNTEREN or num == CN::HCOUNTEREN)
    updateCounterPrivilege();  // Reflect counter accessibility in user/supervisor.
  else if (num == CN::TCONTROL)
    triggers_.enableMachineMode(tcontrolMte());
  else
    hyperPoke(csr);    // Update hypervisor CSR aliased bits.

  // On RV32 the CDE and STCE bits are in MENVCFGH and HENVCFGH.
  if (num == CN::MENVCFG or num == CN::MENVCFGH or num == CN::SENVCFG or
      num == CN::HENVCFG or num == CN::HENVCFGH)
    {
      updateSstc();
      updateSsp();
      updateSmcdeleg();
    }

  // MENVCFG.DTE and HENVCFG.DTE decide whether VSSTATUS.SDT is read-only zero.
  if (num == CN::MENVCFG or num == CN::MENVCFGH or num == CN::HENVCFG or num == CN::HENVCFGH)
    updateVsstatusSdt();

  return true;
}


template <typename URV>
bool
CsRegs<URV>::readTrigger(CsrNumber number, PrivilegeMode mode, URV& value) const
{
  // Determine currently selected trigger.
  URV trigger = 0;
  if (not read(CsrNumber::TSELECT, mode, trigger))
    return false;

  if (number == CsrNumber::TDATA1)
    {
      bool ok = triggers_.readData1(trigger, value);
      if (ok and not hyperEnabled_)
	{
	  // Bits vs and vu are read-only zero if hypervisor is not enabled.
	  if (triggers_.triggerType(trigger) == TriggerType::Mcontrol6)
	    value &= ~(URV(3) << 23);  // Clear bits 23 and 24 (vs and vu).
	}
      return ok;
    }

  if (number == CsrNumber::TDATA2)
    return triggers_.readData2(trigger, value);

  if (number == CsrNumber::TDATA3)
    return triggers_.readData3(trigger, value);

  if (number == CsrNumber::TINFO)
    return triggers_.readInfo(trigger, value);

  return false;
}


template <typename URV>
bool
CsRegs<URV>::peekTrigger(CsrNumber number, PrivilegeMode mode, URV& value) const
{
  // Determine currently selected trigger.
  URV trigger = 0;
  if (not read(CsrNumber::TSELECT, mode, trigger))
    return false;

  if (number == CsrNumber::TDATA1)
    {
      bool ok = triggers_.peekData1(trigger, value);
      if (ok and not hyperEnabled_)
	{
	  // Bits vs and vu are read-only zero if hypervisor is not enabled.
	  if (triggers_.triggerType(trigger) == TriggerType::Mcontrol6)
	    value &= ~(URV(3) << 23);  // Clear bits 23 and 24 (vs and vu).
	}
      return ok;
    }

  if (number == CsrNumber::TDATA2)
    return triggers_.readData2(trigger, value);

  if (number == CsrNumber::TDATA3)
    return triggers_.readData3(trigger, value);

  if (number == CsrNumber::TINFO)
    return triggers_.readInfo(trigger, value);

  return false;
}


template <typename URV>
bool
CsRegs<URV>::writeTrigger(CsrNumber number, PrivilegeMode mode, URV value)
{
  // Determine currently selected trigger.
  URV trigger = 0;
  if (not read(CsrNumber::TSELECT, mode, trigger))
    return false;

  bool dMode = inDebugMode();
  if (number == CsrNumber::TDATA1)
    return triggers_.writeData1(trigger, dMode, value);

  if (number == CsrNumber::TDATA2)
    return triggers_.writeData2(trigger, dMode, value);

  if (number == CsrNumber::TDATA3)
    return triggers_.writeData3(trigger, dMode, value);

  if (number == CsrNumber::TINFO)
    return triggers_.writeInfo(trigger, dMode, value);

  return false;
}


template <typename URV>
bool
CsRegs<URV>::pokeTrigger(CsrNumber number, URV value)
{
  // Determine currently selected trigger.
  URV trigger = 0;
  if (not read(CsrNumber::TSELECT, PrivilegeMode::Machine, trigger))
    return false;

  if (number == CsrNumber::TDATA1)
    return triggers_.pokeData1(trigger, value);

  if (number == CsrNumber::TDATA2)
    return triggers_.pokeData2(trigger,value);

  if (number == CsrNumber::TDATA3)
    return triggers_.pokeData3(trigger, value);

  if (number == CsrNumber::TINFO)
    return triggers_.pokeInfo(trigger, value);

  return false;
}


template <typename URV>
unsigned
CsRegs<URV>::highestIidPrio(uint64_t bits, PrivilegeMode mode, bool virtMode) const
{
  if (not bits)
    return 0;

  const std::vector<InterruptCause>* iidPrioTable = nullptr;

  if (mode == PrivilegeMode::Machine)
    iidPrioTable = &mInterrupts_;
  else if (mode == PrivilegeMode::Supervisor and not virtMode)
    iidPrioTable = &sInterrupts_;
  else
    iidPrioTable = &vsInterrupts_;

  for (InterruptCause ic : *iidPrioTable)
    {
      uint64_t mask = uint64_t(1) << unsigned(ic);
      if (bits & mask)
        return unsigned(ic);
    }
  assert(false);
  return 0;
}


template <typename URV>
bool
CsRegs<URV>::higherIidPrio(uint32_t prio1, uint32_t prio2, PrivilegeMode mode, bool virtMode) const
{

  const std::vector<InterruptCause>* iidPrioTable = nullptr;

  if (mode == PrivilegeMode::Machine)
    iidPrioTable = &mInterrupts_;
  else if (mode == PrivilegeMode::Supervisor and not virtMode)
    iidPrioTable = &sInterrupts_;
  else
    iidPrioTable = &vsInterrupts_;

  auto it1 = std::find(iidPrioTable->begin(), iidPrioTable->end(), InterruptCause(prio1));
  auto it2 = std::find(iidPrioTable->begin(), iidPrioTable->end(), InterruptCause(prio2));

  assert(it1 != iidPrioTable->end() and it2 != iidPrioTable->end());

  return it1 < it2;
}


template <typename URV>
bool
CsRegs<URV>::readTopi(CsrNumber number, URV& value, bool virtMode, bool& hvi,
                      URV vsDeferred) const
{
  using PM = PrivilegeMode;
  using IC = InterruptCause;

  hvi = false;
  value = 0;

  auto mideleg = getImplementedCsr(CsrNumber::MIDELEG);
  URV midelegMask = mideleg? mideleg->read() : 0;

  if (number == CsrNumber::MTOPI)
    {
      auto mip = effectiveMip();
      auto mie = effectiveMie();

      unsigned iid = highestIidPrio(mip & mie & ~midelegMask, PM::Machine, false);
      if (iid)
        {
          unsigned iprio = 1;  // Simplified: IPRIO=1 for all interrupts (AIA 5.2.2)
          if (aclic_ and iid == unsigned(IC::M_EXTERNAL))
            {
              // When ACLIC is present, the IPRIO of the machine external interrupt
              // reflects the top ACLIC source priority so that mithreshold comparisons
              // (which operate on minor interrupt priorities) work correctly.
              unsigned aclicPrio = 0;
              if (aclic_->topInterrupt(true, &aclicPrio, /*ignoreThreshold=*/false))
                iprio = aclicPrio;
            }
          value = (URV(iid) << 16) | URV(iprio);
        }
      return true;
    }

  if (number == CsrNumber::STOPI or number == CsrNumber::VSTOPI)
    {
      if (not virtMode and number == CsrNumber::STOPI)
        {
          auto hideleg = getImplementedCsr(CsrNumber::HIDELEG);
          URV hidelegMask = hideleg? hideleg->read() : 0;

          auto sip = effectiveSip();
          auto sie = effectiveSie();

          URV hipVal = 0;
          readHip(hipVal);

          auto hie = getImplementedCsr(CsrNumber::HIE);
          URV hieVal = hie? hie->read() : 0;

          unsigned iid = highestIidPrio(((sip & sie) | (hipVal & hieVal)) & ~hidelegMask, PM::Supervisor, false);
          if (iid)
            {
              unsigned iprio = 1;  // Simplified: IPRIO=1 for all interrupts (AIA 5.2.2)
              if (aclic_ and aclic_->hasSupervisorDomain() and iid == unsigned(IC::S_EXTERNAL))
                {
                  // When ACLIC has a supervisor domain, the IPRIO of the supervisor
                  // external interrupt reflects the top ACLIC supervisor source priority.
                  unsigned aclicPrio = 0;
                  if (aclic_->topInterrupt(false, &aclicPrio, /*ignoreThreshold=*/false))
                    iprio = aclicPrio;
                }
              value = (URV(iid) << 16) | URV(iprio);
            }
          return true;
        }

      auto vsip = effectiveVsip();
      auto vsie = effectiveVsie();
      auto vs = vsInterruptToS(vsip & vsie & ~vsDeferred);

      auto hvictl = getImplementedCsr(CsrNumber::HVICTL);
      if (hvictl)
        {
          HvictlFields hvf = hvictl->read();

          // See section 6.3.3 of interrupt spec.

          URV prio = 0;
          if ((vs >> unsigned(IC::S_EXTERNAL)) & 1)  // A: Bit 9 is 1 in VSIP and VSIE.
            {
              URV hsVal = regs_.at(size_t(CsrNumber::HSTATUS)).read();
              HstatusFields<URV> hsf(hsVal);
              unsigned vgein = hsf.bits_.VGEIN;

              unsigned id = 0;
              if (imsic_ and vgein and not (vgein >= imsic_->guestCount()))
                id = imsic_->guestTopId(vgein);
              if (id != 0)
                {
                  // First case of 6.3.3: A and VGEIN valid and VSTOPEI not zero.
                  prio = id;
                  if (prio > 255)
                    value = (unsigned(IC::S_EXTERNAL) << 16) | 255; // prio greater than 255
                  else
                    value = (unsigned(IC::S_EXTERNAL) << 16) | prio; // prio always non-zero
                }
              else if (vgein == 0 and hvf.bits_.IID == unsigned(IC::S_EXTERNAL) and
                       hvf.bits_.IPRIO != 0)
                {
                  // Second case of 6.3.3.: A and VGEIN is 0 and IID is 9 and IPRIO != 0
                  prio = hvf.bits_.IPRIO; // prio always within 1 <= prio <= 255
                  value = (unsigned(IC::S_EXTERNAL) << 16) | prio;
                }
              else
                {
                  // Third case: Neither first or second case applies.
                  prio = 256;
                  value = (unsigned(IC::S_EXTERNAL) << 16) | 255; // prio greater than 255
                }
            }

          if (not hvf.bits_.VTI)
            {
              // Fourth case of 6.3.3: highest priority pending-and-enabled major interrupt
              // other than SEI using the priority numbers of hviprio1/hviprio2. A zero
              // priority number means default order: above every priority number for an
              // interrupt whose default priority is higher than that of SEI and below
              // every priority number otherwise.
              URV value2 = 0;
              URV prio2 = 0;
              unsigned iid2 = 0;
              {
                uint64_t hvp1 = getImplementedCsr(CsrNumber::HVIPRIO1) ? read64(CsrNumber::HVIPRIO1) : 0;
                uint64_t hvp2 = getImplementedCsr(CsrNumber::HVIPRIO2) ? read64(CsrNumber::HVIPRIO2) : 0;
                static constexpr std::array<unsigned, 8> hvp1Ids = { 0, 1, 4, 5, 8, 13, 14, 15 };

                auto cands = uint64_t(vs) & ~(uint64_t(1) << unsigned(IC::S_EXTERNAL));
                for (unsigned id = 1; id < 8*sizeof(URV) and id < 64; ++id)
                  {
                    if (not ((cands >> id) & 1))
                      continue;

                    unsigned num = 0;  // Priority number of id.
                    if (id >= 16 and id <= 23)
                      num = (hvp2 >> (8*(id - 16))) & 0xff;
                    else
                      for (unsigned i = 1; i < hvp1Ids.size(); ++i)
                        if (hvp1Ids.at(i) == id)
                          num = (hvp1 >> (8*i)) & 0xff;

                    URV key = num;
                    if (num == 0 and not higherIidPrio(id, unsigned(IC::S_EXTERNAL), PM::Supervisor, false))
                      key = 256;

                    if (iid2 == 0 or key < prio2 or
                        (key == prio2 and higherIidPrio(id, iid2, PM::Supervisor, false)))
                      {
                        iid2 = id;
                        prio2 = key;
                      }
                  }
              }
              if (iid2)
                value2 = (URV(iid2) << 16) | (prio2 > 255 ? 255 : prio2);

              if ((not value and not value2) or
                  (value and not value2))
                {
                  if (hvf.bits_.IPRIOM == 0 and value != 0)
                    value = (value & ~URV(0xfff)) | 1;  // Bottom of sec 6.3.3 of interrupt spec
                  return true;
                }

              if (prio2 < prio or (not value and value2))
                {
                  prio = prio2;
                  value = value2;
                }
              else if (prio2 == prio)
                {
                  // ties broken by default priority (IID)
                  unsigned iid1 = value >> 16;
                  assert(iid1 != iid2);
                  if (higherIidPrio(iid2, iid1, PM::Supervisor, false))
                    {
                      prio = prio2;
                      value = value2;
                    }
                }
            }
          else if (hvf.bits_.VTI and hvf.bits_.IID != unsigned(IC::S_EXTERNAL))
            {
              // Fifth case of 6.3.3.
              // Priority solely determined by DPR
              // What's interesting is IID=0 is actually valid here.
              URV value2 = 0;
              URV prio2 = hvf.bits_.IPRIO; // can't be greater than 255
              unsigned iid2 = hvf.bits_.IID;

              if (hvf.bits_.DPR and not prio2) // lower priority
                {
                  prio2 = 256;
                  value2 = (iid2 << 16) | 255;
                }
              else
                value2 = (iid2 << 16) | prio2;

              if (((prio2 < prio) or (not value)) or
                  ((prio2 == prio) and not hvf.bits_.DPR))
                {
                  hvi = true;
                  prio = prio2;
                  value = value2;
                }
            }

          if ((value or hvi) and not hvf.bits_.IPRIOM)
            {
              value &= ~URV(0xff);
              value |= 1;
            }
        }

      return true;
    }

  return false;
}


// Spec §Smnip "Default major interrupt priorities" (used when AIA iprio array
// is read-only zero / unconfigured).
static inline unsigned
defaultMajorIprio(unsigned iid)
{
  using IC = WdRiscv::InterruptCause;
  switch (IC(iid))
    {
    case IC::S_SOFTWARE: return 1;  // SSIP
    case IC::S_TIMER:    return 2;  // STIP
    case IC::S_EXTERNAL: return 3;  // SEIP
    case IC::M_SOFTWARE: return 4;  // MSIP
    case IC::M_TIMER:    return 5;  // MTIP
    case IC::M_EXTERNAL: return 6;  // MEIP
    default: break;
    }
  return 1;
}


template <typename URV>
bool
CsRegs<URV>::readTopsi(bool isMachine, URV& value) const
{
  using CN = CsrNumber;
  using PM = PrivilegeMode;
  using IC = InterruptCause;

  // Determine top external (from ACLIC) and top major.
  unsigned extId = 0, extPrio = 0;
  if (aclic_ and (isMachine or aclic_->hasSupervisorDomain()))
    extId = aclic_->topInterrupt(isMachine, &extPrio, /*ignoreThreshold=*/false);

  unsigned majId = 0;
  if (isMachine)
    {
      auto mideleg = getImplementedCsr(CN::MIDELEG);
      URV midelegMask = mideleg? mideleg->read() : 0;
      auto mip = effectiveMip();
      auto mie = effectiveMie();
      majId = highestIidPrio(mip & mie & ~midelegMask, PM::Machine, false);
    }
  else
    {
      auto sip = effectiveSip();
      auto sie = effectiveSie();
      majId = highestIidPrio(sip & sie, PM::Supervisor, false);
    }

  // If the top major is M_EXTERNAL/S_EXTERNAL, the actual claim is on the
  // top ACLIC external source — fold extId in and drop the M/S_EXTERNAL.
  bool extIsActive = (extId != 0)
                  && (majId == unsigned(isMachine ? IC::M_EXTERNAL : IC::S_EXTERNAL));

  // Apply threshold gating: if a candidate's IPRIO >= NIP_THRESHOLD it doesn't
  // appear in xtopsi (already done inside Aclic::topInterrupt for extId).  For
  // major interrupts, do the same comparison here.
  CN threshCsr = isMachine ? CN::MITHRESHOLD : CN::SITHRESHOLD;
  URV threshVal = 0;
  (void) peek(threshCsr, threshVal);
  threshVal &= URV(0x1FF);
  // 9-bit value >= 2^IPRIOLEN means "all enabled" (threshold disabled).
  unsigned ipriolen = aclic_ ? aclic_->ipriolen() : 8;
  bool threshDisabled = (threshVal >= (URV(1) << ipriolen));

  unsigned majPrio = majId ? defaultMajorIprio(majId) : 0;
  // If the major is *_EXTERNAL but extId==0 (no external pending+enabled
  // matched), the major still counts and uses default *_EXTERNAL priority.
  // Otherwise, when extIsActive=true, hide the major and use the external.
  unsigned candId   = 0;
  unsigned candPrio = 0;
  bool     candIsMajor = false;
  if (extIsActive)
    {
      candId = extId;
      candPrio = extPrio;
      candIsMajor = false;
    }
  else if (majId)
    {
      if (not threshDisabled and URV(majPrio) >= threshVal)
        candId = 0;  // suppressed by threshold
      else
        {
          candId = majId;
          candPrio = majPrio;
          candIsMajor = true;
        }
    }

  if (candId == 0)
    {
      // Spec: SIID=0, IPRIO=xithreshold.iprio (Smnip-aware behavior).
      value = threshVal;
      return true;
    }

  using SRV = typename std::make_signed_t<URV>;
  SRV siidSigned = candIsMajor ? -SRV(candId) : SRV(candId);
  URV siidU = static_cast<URV>(siidSigned);
  value = (siidU << 16) | (URV(candPrio) & URV(0x1FF));
  return true;
}


template <typename URV>
bool
CsRegs<URV>::writeTopsi(bool isMachine, URV value)
{
  using CN = CsrNumber;
  // Step 1: source[16:8] → xithreshold.iprio (9-bit).
  CN threshCsr = isMachine ? CN::MITHRESHOLD : CN::SITHRESHOLD;
  auto threshReg = getImplementedCsr(threshCsr);
  if (threshReg)
    {
      threshReg->write((value >> 8) & URV(0x1FF));
      recordWrite(threshCsr);
      if (aclic_)
        {
          auto t = static_cast<uint16_t>(threshReg->read() & 0x1FF);
          if (isMachine) aclic_->setMithreshold(t);
          else           aclic_->setSithreshold(t);
        }
    }

  // Step 2: clear pending bit of the reported interrupt (external only — for
  // major interrupts the spec leaves pending semantics to mip).  Reuse the
  // same arbitration logic as readTopsi.
  URV reported = 0;
  (void) readTopsi(isMachine, reported);
  using SRV = typename std::make_signed_t<URV>;
  SRV siidSigned = static_cast<SRV>(reported) >> 16;  // arithmetic shift
  if (siidSigned > 0 and aclic_)
    {
      auto src = static_cast<unsigned>(siidSigned);
      aclic_->tryClearPending(isMachine, src);
    }
  // Major (siidSigned < 0): pending lives in mip; software is responsible for
  // clearing where applicable (mtimer / msoftware / etc.).

  // Step 3: raise xithreshold.iprio to reported IPRIO.
  URV reportedPrio = reported & URV(0x1FF);
  if (threshReg)
    {
      threshReg->write(reportedPrio);
      recordWrite(threshCsr);
      if (aclic_)
        {
          if (isMachine) aclic_->setMithreshold(static_cast<uint16_t>(reportedPrio));
          else           aclic_->setSithreshold(static_cast<uint16_t>(reportedPrio));
        }
    }
  return true;
}


template <typename URV>
unsigned
CsRegs<URV>::getPmpConfigByteFromPmpAddr(CsrNumber csrn) const
{
  if (csrn < CsrNumber::PMPADDR0 or csrn > CsrNumber::PMPADDR63)
    return 0;

  unsigned pmpIx = unsigned(csrn) - unsigned(CsrNumber::PMPADDR0);

  // Determine rank of config register corresponding to pmpIx.
  unsigned cfgOffset = pmpIx / 4; // 0, 1, 2, ... or 15.

  // Identify byte within config register.
  unsigned byteIx = pmpIx % 4;

  if (not rv32_)
    {
      cfgOffset = (cfgOffset / 2) * 2;  // 0, 2, 4, ... or 14
      byteIx = pmpIx % 8;
    }

  CsrNumber cfgNum = advance(CsrNumber::PMPCFG0, cfgOffset);

  auto val = peek(cfgNum);
  return (val >> 8*byteIx) & 0xff;
}


template <typename URV>
URV
CsRegs<URV>::adjustPmpValue(CsrNumber csrn, URV value) const
{
  if (csrn < CsrNumber::PMPADDR0 or csrn > CsrNumber::PMPADDR63)
    return value;   // Not a PMPADDR CSR.

  unsigned byte = getPmpConfigByteFromPmpAddr(csrn);
  value = URV(pmpMgr_.adjustPmpValue(value, byte, rv32_));
  return value;
}


template <typename URV>
URV
CsRegs<URV>::legalizeDcsr(URV prev, URV next, URV mask) const
{
  DcsrFields<URV> dcsr{(next & mask) | (prev & ~mask)};
  DcsrFields<URV> prevDcsr{prev};

  if (not hyperEnabled_)
    dcsr.bits_.V = prevDcsr.bits_.V = 0;

  auto supported = [this] (const DcsrFields<URV>& f) {
    auto pm = PrivilegeMode{f.bits_.PRV};
    return isPrivilegeModeSupported(pm) and not (f.bits_.V and pm == PrivilegeMode::Machine);
  };

  if (supported(dcsr))
    return dcsr.value_;

  if (not mapIllegalPrivilegeToLowest_ and supported(prevDcsr))
    {
      dcsr.bits_.PRV = prevDcsr.bits_.PRV;
      dcsr.bits_.V = prevDcsr.bits_.V;
    }
  else
    {
      dcsr.bits_.PRV = unsigned(lowestPrivilegeMode());
      dcsr.bits_.V = 0;
    }
  return dcsr.value_;
}


template <typename URV>
void
CsRegs<URV>::relegalizeDcsr()
{
  auto dcsr = getImplementedCsr(CsrNumber::DCSR);
  if (not dcsr)
    return;
  auto val = dcsr->read();
  auto legal = legalizeDcsr(val, val, ~URV(0));
  if (legal != val)
    dcsr->pokeNoMask(legal);
}


template <typename URV>
URV
CsRegs<URV>::legalizeSrmcfg(Csr<URV>* csr, URV prev, URV next) const
{
  SrmcfgFields<URV> pf(prev);    // Previous value of csr.

  SrmcfgFields<URV> nf(next);    // Value to be written.

  // If value to be written does not fit in implemented bits of a field, previous value is
  // retained.
  SrmcfgFields<URV> masked(next & csr->getPokeMask());

  if (nf.bits_.rcid_ != masked.bits_.rcid_)
    nf.bits_.rcid_ = pf.bits_.rcid_;

  if (nf.bits_.mcid_ != masked.bits_.mcid_)
    nf.bits_.mcid_ = pf.bits_.mcid_;

  return nf.value_;
}


template <typename URV>
URV
CsRegs<URV>::legalizeEnvcfg(URV prev, URV next) const
{
  MenvcfgFields<URV> pf(prev);  // Previous value of envcfg csr.
  MenvcfgFields<URV> nf(next);  // Value to be written.

  if (nf.bits_.CBIE == 2)
    nf.bits_.CBIE = pf.bits_.CBIE;   // New value reserved. Keep old.
  return nf.value_;
}


template <typename URV>
URV
CsRegs<URV>::legalizeSctrdepth(URV prev, URV next) const
{
  // DEPTH (bits 2:0): 000=16, 001=32, 010=64, 011=128, 100=256; 101/110/111 reserved.
  URV depth = next & URV(0x7);
  if (depth == 0b101 or depth == 0b110 or depth == 0b111)
    {
      next &= ~URV(0x7);
      next |= (prev & URV(0x7));
    }
  return next;
}


template <typename URV>
URV
CsRegs<URV>::legalizeSctrstatus(URV /*prev*/, URV next) const
{
  // WRPTR (bits 7:0): only the low log2(depth) bits are live for the current SCTRDEPTH;
  // the rest read back as 0 (smctr.adoc).
  URV wrptr = next & URV(0xff) & URV(ctrWrptrMask());
  return (next & ~URV(0xff)) | wrptr;
}


template <typename URV>
void
CsRegs<URV>::updateScountovfValue(CsrNumber mhpmNum)
{
  using CN = CsrNumber;

  auto scountovf = getImplementedCsr(CN::SCOUNTOVF);
  if (not scountovf)
    {
      assert(0 && "Error: Assertion failed");
      return;
    }

  auto mhpm = getImplementedCsr(mhpmNum);
  if (not mhpm)
    {
      assert(0 && "Error: Assertion failed");
      return;
    }

  URV value = mhpm->read();
  bool of = value >> (8*sizeof(URV) - 1);

  URV ix = 3;
  if (rv32_)
    {
      assert(mhpmNum >= CN::MHPMEVENT3H and mhpmNum <= CN::MHPMEVENT31H);
      ix += uint32_t(mhpmNum) - uint32_t(CN::MHPMEVENT3H);
    }
  else
    {
      assert(mhpmNum >= CN::MHPMEVENT3 and mhpmNum <= CN::MHPMEVENT31);
      ix += uint32_t(mhpmNum) - uint32_t(CN::MHPMEVENT3);
    }

  URV mask = ~ (1 << ix);
  URV prev = scountovf->read() & mask;
  scountovf->poke(of << ix | prev);
}


template <typename URV>
bool
CsRegs<URV>::isPmpaddrLocked(CsrNumber csrn) const
{
  if (csrn < CsrNumber::PMPADDR0 or csrn > CsrNumber::PMPADDR63)
    return false;   // Not a PMPADDR CSR.

  unsigned byte = getPmpConfigByteFromPmpAddr(csrn);
  bool locked = byte & 0x80;
  if (locked)
    return true;

  // If the next PMPADDR is top-of-range and is locked, then the
  // current PMADDR is considered to be locked.
  if (csrn >= CsrNumber::PMPADDR63)
    return false;  // No next PMPADDR register.

  CsrNumber csrn2 = advance(csrn, 1);
  byte = getPmpConfigByteFromPmpAddr(csrn2);
  locked = byte & 0x80;
  bool tor = ((byte >> 3) & 3) == 1;
  return locked and tor;
}


template <typename URV>
void
CsRegs<URV>::updateCounterPrivilege()
{
  URV mMask = 0;
  bool peekOk = peek(CsrNumber::MCOUNTEREN, mMask);

  // A bit in SCOUNTINHIBIT is visible if corresponding bit is set in MCOUNTEREN;
  // otherwise, it is read-only-zero.
  auto mci = findCsr(CsrNumber::MCOUNTINHIBIT);
  auto sci = findCsr(CsrNumber::SCOUNTINHIBIT);
  URV sciMask = mMask & mci->getPokeMask();
  sci->setReadMask(sciMask);
  sci->setWriteMask(sciMask);

  if (not peekOk)
    return;  // MCOUNTEREN is not implemented.

  URV sMask = peek(CsrNumber::SCOUNTEREN);
  URV hMask = peek(CsrNumber::HCOUNTEREN);

  // Bits 0, 1, 2, 3 to 31 of mask correspond to CYCLE, TIME, INSTRET,
  // HPMCOUNTER3 to HPMCOUNTER31
  for (unsigned i = 0; i < 32; ++i)
    {
      bool mFlag = (mMask >> i) & 1;
      PrivilegeMode nextMode = PrivilegeMode::Machine;
      bool virtAccess = false;

      if (mFlag)
        {
          if (superEnabled_)
            {
              nextMode = PrivilegeMode::Supervisor;
              bool sFlag = (sMask >> i) & 1;

              if (sFlag and userEnabled_)
                nextMode = PrivilegeMode::User;
            }
          else if (userEnabled_)
            nextMode = PrivilegeMode::User;

          // from the spec, if counter is visible from VU, by effect it will also be
          // visible from U i.e. if a counter is visible from U and VS, then it must also
          // be visible to VU.
          if (hyperEnabled_)
            virtAccess = (hMask >> i) & 1;
        }

      unsigned num = i + unsigned(CsrNumber::CYCLE);

      auto csrn = CsrNumber(num);
      auto csr = getImplementedCsr(csrn);
      if (csr)
        {
          csr->setPrivilegeMode(nextMode);
          csr->setHypervisor(!virtAccess);
        }

      csrn = advance(CsrNumber::CYCLEH, i);
      csr = getImplementedCsr(csrn);
      if (csr)
        {
          csr->setPrivilegeMode(nextMode);
          csr->setHypervisor(!virtAccess);
        }
    }

  // Both STCE and TM control (v)stimecmp accessability.
  bool stce = menvcfgStce(); mMask &= (stce << 1);
  bool hstce = henvcfgStce(); hMask &= (hstce << 1);

  auto stimecmp = getImplementedCsr(CsrNumber::STIMECMP);
  auto stimecmph = getImplementedCsr(CsrNumber::STIMECMPH);
  for (auto csr : {stimecmp, stimecmph})
    {
      if (csr)
        {
          if ((mMask & 2) == 0)  // TM bit clear in mcounteren.
            csr->setPrivilegeMode(PrivilegeMode::Machine);
          else if (superEnabled_)
            csr->setPrivilegeMode(PrivilegeMode::Supervisor);
	  if (hyperEnabled_)
	    {
	      bool noVs = (mMask & 2) == 2 and (hMask & 2) == 0;
	      csr->setHypervisor(noVs);  // Not accessible from VS
	    }
        }
    }

  auto vstimecmp = getImplementedCsr(CsrNumber::VSTIMECMP);
  auto vstimecmph = getImplementedCsr(CsrNumber::VSTIMECMPH);
  for (auto csr : {vstimecmp, vstimecmph})
    {
      if (csr)
        {
          if ((mMask & 2) == 0)  // TM bit clear in mcounteren.
            csr->setPrivilegeMode(PrivilegeMode::Machine);
          else if (superEnabled_)
            csr->setPrivilegeMode(PrivilegeMode::Supervisor);
        }
    }
}


template <typename URV>
bool
CsRegs<URV>::updateVirtInterrupt(URV value, bool poke)
{
  auto mip = getImplementedCsr(CsrNumber::MIP);
  if (not mip)
    return false;

  // We set SEIP in MVIP.
  URV b9 = 0x200;
  if (poke)
    mip->poke(value & ~b9);
  else
    mip->write(value & ~b9);

  // All bits from new value of MIP except bit 9.
  value = mip->read() | (value & b9);

  auto mvien = getImplementedCsr(CsrNumber::MVIEN);
  auto mvip = getImplementedCsr(CsrNumber::MVIP);

  if (mvien and mvip)
    {
      URV mask = 0;  // Bits updated in MVIP
      URV mvienVal = mvien ? mvien->read() : 0;

      // Bit 9 of MVIP is an alias to bit 9 in MIP if bit 9 is zero in MVIEN.
      URV b9 = 0x200;
      mask |= b9 & ~mvienVal;  // BIT 9 updated in MVIP if it is zero in MVIEN.

      // Write aliasing bits. The write is recorded whenever the aliasing mask
      // makes MVIP the register the instruction wrote, as is done for the
      // reverse direction in writeMvip.
      if (mask)
        {
          if (poke)
            mvip->poke((mvip->read() & ~mask) | (value & mask));
          else
            {
              mvip->write((mvip->read() & ~mask) | (value & mask));
              recordWrite(mvip->getNumber());
            }
        }
    }
  return true;
}


template <typename URV>
void
CsRegs<URV>::updateCounterControl(CsrNumber csrn)
{
  unsigned counterIx = 0;
  if (not getIndexOfMhpmevent(csrn, counterIx))
    {
      assert(0 && "Error: Assertion failed");
      return;
    }

  // This gets 64-bit value (MHPMEVEN and MHPMEVENTH in rv32).
  uint64_t value = 0;
  if (not getMhpmeventValue(counterIx, value))
    {
      assert(0 && "Error: Assertion failed");
      return;
    }

  uint32_t mask = ~uint32_t(0);  // All privilege modes enabled.
  MhpmeventFields fields(value);

  uint64_t event = fields.bits_.EVENT;

  if (hasPerfEventSet_)
    {
      if (not perfEventSet_.contains(event))
        event = 0;   // Event not supported, legalize to zero.
    }
  else if (event > maxEventId_)
    event = 0;  // Event not supported, legalize to zero.

  if (cofEnabled_)
    {
      if (fields.bits_.MINH)
	mask &= ~ PerfRegs::privModeToMask(PrivilegeMode::Machine, false);
      if (fields.bits_.SINH)
	mask &= ~ PerfRegs::privModeToMask(PrivilegeMode::Supervisor, false);
      if (fields.bits_.UINH)
	mask &= ~ PerfRegs::privModeToMask(PrivilegeMode::User, false);
      if (fields.bits_.VSINH)
	mask &= ~ PerfRegs::privModeToMask(PrivilegeMode::Supervisor, true);
      if (fields.bits_.VUINH)
	mask &= ~ PerfRegs::privModeToMask(PrivilegeMode::User, true);
    }

  assignEventToCounter(event, counterIx, mask);
}


template <typename URV>
void
CsRegs<URV>::addMachineFields()
{
  constexpr unsigned xlen = sizeof(URV)*8;
  setCsrFields(CsrNumber::MVENDORID, {{"OFFSET", 7}, {"BANK", 25}});
  setCsrFields(CsrNumber::MARCHID, {{"marchid", xlen}});
  setCsrFields(CsrNumber::MIMPID, {{"mimpid", xlen}});
  setCsrFields(CsrNumber::MHARTID, {{"mhartid", xlen}});
  setCsrFields(CsrNumber::MCONFIGPTR, {{"mconfigptr", xlen}});
  setCsrFields(CsrNumber::MISA, {{"EXT", 26}, {"zero", xlen - 28}, {"MXL", 2}});
  setCsrFields(CsrNumber::MEDELEG, {{"medeleg", xlen}});
  setCsrFields(CsrNumber::MIDELEG, {{"mideleg", xlen}});
  setCsrFields(CsrNumber::MIE,
    {{"zero", 1}, {"SSIE", 1}, {"zero", 1}, {"MSIE", 1},
     {"zero", 1}, {"STIE", 1}, {"zero", 1}, {"MTIE", 1},
     {"zero", 1}, {"SEIE", 1}, {"zero", 1}, {"MEIE", 1},
     {"zero", 1}, {"LCOFIE", 1}, {"zero", xlen - 14}});
  setCsrFields(CsrNumber::MIP,
    {{"zero", 1}, {"SSIP", 1}, {"zero", 1}, {"MSIP", 1},
     {"zero", 1}, {"STIP", 1}, {"zero", 1}, {"MTIP", 1},
     {"zero", 1}, {"SEIP", 1}, {"zero", 1}, {"MEIP", 1},
     {"zero", 1}, {"LCOFIP", 1}, {"zero", xlen - 14}});
  setCsrFields(CsrNumber::MTVEC, {{"MODE", 2}, {"BASE", xlen - 2}});

  std::vector<typename Csr<URV>::Field> mcount = {{"CY", 1}, {"TM", 1}, {"IR", 1}};
  std::vector<typename Csr<URV>::Field> hpm;
  for (unsigned i = 3; i <= 31; ++i)
    hpm.push_back({"HPM" + std::to_string(i), 1});
  mcount.insert(mcount.end(), hpm.begin(), hpm.end());
  setCsrFields(CsrNumber::MCOUNTEREN, mcount);
  mcount.at(1) = {"zero", 1}; // TM cleared for MCOUNTINHIBIT
  setCsrFields(CsrNumber::MCOUNTINHIBIT, mcount);
  setCsrFields(CsrNumber::MSCRATCH, {{"mscratch", xlen}});
  setCsrFields(CsrNumber::MEPC, {{"mepc", xlen}});
  setCsrFields(CsrNumber::MCAUSE, {{"CODE", xlen - 1}, {"INT", 1}});
  setCsrFields(CsrNumber::MTVAL, {{"mtval", xlen}});
  setCsrFields(CsrNumber::MCYCLE, {{"mcycle", xlen}});
  setCsrFields(CsrNumber::MINSTRET, {{"minstret", xlen}});

  // smrnmi
  setCsrFields(CsrNumber::MNSCRATCH,{{"MNSCRATCH", xlen}});
  setCsrFields(CsrNumber::MNEPC,    {{"MNEPC", xlen}});
  setCsrFields(CsrNumber::MNCAUSE,  {{"CODE", xlen - 1}, {"INT", 1}});
  setCsrFields(CsrNumber::MNSTATUS,
      {{"res0", 3}, {"NMIE",   1}, {"res1", 3}, {"MNPV", 1},
       {"res2", 1}, {"MNPELP", 1}, {"res3", 1}, {"MNPP", 2}, {"res4", xlen-13}});

  if (rv32_)
    {
       setCsrFields(CsrNumber::MSTATEEN0, {{"C", 1}, {"FCSR", 1}, {"JVT", 1}, {"zero", 29}});
       setCsrFields(CsrNumber::MSTATEEN0H, {{"zero", 23}, {"SRMCFG", 1}, {"P1P13", 1},{"CNTXT", 1}, {"IMSIC", 1}, {"AIA", 1},
                                           {"CSRIND",1}, {"zero",  1},{"ENVCFG",1}, {"SEO", 1}});
       // no fields defined yet for mstateen1,2,3
       setCsrFields(CsrNumber::MSTATEEN1H, {{"zero", 31}, {"SEO", 1}});
       setCsrFields(CsrNumber::MSTATEEN2H, {{"zero", 31}, {"SEO", 1}});
       setCsrFields(CsrNumber::MSTATEEN3H, {{"zero", 31}, {"SEO", 1}});
    }
  else
    {
       setCsrFields(CsrNumber::MSTATEEN0, {{"C", 1},    {"FCSR", 1}, {"JVT", 1}, {"zero", 50}, {"ACLIC", 1}, {"zero", 1},
                                           {"SRMCFG", 1}, {"P1P13", 1}, {"CNTXT",1},
                                           {"IMSIC", 1},{"AIA",1}, {"CSRIND",1}, {"zero",1}, {"ENVCFG", 1}, {"SEO",  1}});
       setCsrFields(CsrNumber::MSTATEEN1, {{"zero", 63}, {"SEO", 1}});
       setCsrFields(CsrNumber::MSTATEEN2, {{"zero", 63}, {"SEO", 1}});
       setCsrFields(CsrNumber::MSTATEEN3, {{"zero", 63}, {"SEO", 1}});
    }

  if (rv32_)
    {
      setCsrFields(CsrNumber::MSTATUS,
        {{"UIE",  1}, {"SIE",  1}, {"res1", 1}, {"MIE",   1},
         {"UPIE", 1}, {"SPIE", 1}, {"UBE",  1}, {"MPIE",  1},
         {"SPP",  1}, {"VS",   2}, {"MPP",  2}, {"FS",    2},
         {"XS",   2}, {"MPRV", 1}, {"SUM",  1}, {"MXR",   1},
         {"TVM",  1}, {"TW",   1}, {"TSR",  1}, {"res0",  8},
         {"SD",   1}});
      setCsrFields(CsrNumber::MSTATUSH,
         {{"res1", 4}, {"SBE", 1}, {"MBE", 1}, {"GVA",   1},
	  {"MPV",  1}, {"res0", 24}});
      setCsrFields(CsrNumber::MENVCFG,
        {{"FIOM", 1}, {"res0",  3}, {"CBIE", 2}, {"CBCFE", 1},
         {"CBZE", 1}, {"res1", 24}});
      setCsrFields(CsrNumber::MENVCFGH,
        {{"PMM", 2}, {"res0", 28}, {"PBMTE", 1}, {"STCE", 1}});
      setCsrFields(CsrNumber::MSECCFGH,
        {{"PMM", 2}, {"Zero", 30}});
      setCsrFields(CsrNumber::MCYCLEH, {{"mcycleh", 32}});
      setCsrFields(CsrNumber::MINSTRETH, {{"minstreth", 32}});
    }
  else
    {
      setCsrFields(CsrNumber::MSTATUS,
        {{"UIE",  1},  {"SIE",  1}, {"res2", 1}, {"MIE",   1},
         {"UPIE", 1},  {"SPIE", 1}, {"UBE",  1}, {"MPIE",  1},
         {"SPP",  1},  {"VS",   2}, {"MPP",  2}, {"FS",    2},
         {"XS",   2},  {"MPRV", 1}, {"SUM",  1}, {"MXR",   1},
         {"TVM",  1},  {"TW",   1}, {"TSR",  1}, {"res1",  9},
         {"UXL",  2},  {"SXL",  2}, {"SBE",  1}, {"MBE",   1},
         {"GVA",  1},  {"MPV",  1}, {"res0", 23}, {"SD",   1}});
      setCsrFields(CsrNumber::MENVCFG,
        {{"FIOM", 1}, {"res0",  3}, {"CBIE", 2}, {"CBCFE", 1},
         {"CBZE", 1}, {"res1", 24}, {"PMM",  2}, {"res2", 27},
         {"ADUE", 1}, {"PBMTE", 1}, {"STCE", 1}});
      setCsrFields(CsrNumber::MSECCFG,
        {{"MML", 1}, {"MMWP", 1}, {"RLB", 1}, {"Zero", 5}, {"USEED", 1}, {"SSEED", 1}, {"Zero", 22},
        {"PMM",2}, {"Zero", 30}});
    }

  unsigned pmpIx = 0;
  for (unsigned i = 0; i < 16; i += 2)
    {
      std::vector<typename Csr<URV>::Field> pmps;

      if (rv32_)
        {
          CsrNumber csrNum = advance(CsrNumber::PMPCFG0, i + 1);
          unsigned end = pmpIx + 4;
          for (; pmpIx < end; pmpIx++)
            {
              std::string name = "pmp" + std::to_string(pmpIx) + "cfg";
              pmps.push_back({name + "R", 1});
              pmps.push_back({name + "W", 1});
              pmps.push_back({name + "X", 1});
              pmps.push_back({name + "A", 2});
              pmps.push_back({name + "zero", 2});
              pmps.push_back({name + "L", 1});
            }
          setCsrFields(csrNum, pmps);
        }
      else
        {
          CsrNumber csrNum = advance(CsrNumber::PMPCFG0, i);
          unsigned end = pmpIx + 8;
          for (; pmpIx < end; pmpIx++)
            {
              std::string name = "pmp" + std::to_string(pmpIx) + "cfg";
              pmps.push_back({name + "R", 1});
              pmps.push_back({name + "W", 1});
              pmps.push_back({name + "X", 1});
              pmps.push_back({name + "A", 2});
              pmps.push_back({name + "zero", 2});
              pmps.push_back({name + "L", 1});
            }

          setCsrFields(csrNum, pmps);
        }
    }
  for (unsigned i = 0; i < 64; ++i)
    {
      auto csrNum = advance(CsrNumber::PMPADDR0, i);
      if (rv32_)
        setCsrFields(csrNum, {{"addr", 32}});
      else
        setCsrFields(csrNum, {{"addr", 54}, {"zero", 10}});
    }

  for (unsigned i = 0; i < 16; ++i)
    {
      auto csrNum = advance(CsrNumber::PMACFG0, i);
      setCsrFields(csrNum,
      {{"permission",         3},     {"memtype",   2}, {"amotype", 2},
       {"cache_or_combining", 1},     {"coherency", 1}, {"res1",    3},
       {"pa",                44},     {"res0",      2}, {"size",    6}});
    }

  for (unsigned i = 3; i <= 31; ++i)
    {
      CsrNumber csrNum = advance(CsrNumber::MHPMCOUNTER3, i - 3);
      std::string name = "mhpmcounter" + std::to_string(i);
      setCsrFields(csrNum, {{name, xlen}});
      if (rv32_)
        {
          // High register counterpart of mhpmcounter.
          csrNum = advance(CsrNumber::MHPMCOUNTER3H, i - 3);
          name += "h";
          setCsrFields(csrNum, {{name, xlen}});
        }

      csrNum = advance(CsrNumber::MHPMEVENT3, i - 3);
      name = "mhpmevent" + std::to_string(i);
      if (rv32_)
        {
          setCsrFields(csrNum, {{name, xlen}});

          // High register counterpart of mhpmevent
          csrNum = advance(CsrNumber::MHPMEVENT3H, i - 3);
          name += "h";
        }
      setCsrFields(csrNum,
        {{name, xlen - 8}, {"res", 2}, {"VUINH", 1}, {"VSINH", 1},
        {"UINH", 1}, {"SINH", 1}, {"MINH", 1}, {"OF", 1}});
    }
}


template <typename URV>
void
CsRegs<URV>::addSupervisorFields()
{
  constexpr unsigned xlen = sizeof(URV)*8;
  setCsrFields(CsrNumber::STVEC, {{"MODE", 2}, {"BASE", xlen - 2}});

  std::vector<typename Csr<URV>::Field> scount = {{"CY", 1}, {"TM", 1}, {"IR", 1}};
  std::vector<typename Csr<URV>::Field> hpm;
  for (unsigned i = 3; i <= 31; ++i)
    hpm.push_back({"HPM" + std::to_string(i), 1});
  scount.insert(scount.end(), hpm.begin(), hpm.end());
  setCsrFields(CsrNumber::SCOUNTEREN, scount);

  std::vector<typename Csr<URV>::Field> scountInh = {{"CY", 1}, {"TM", 1}, {"IR", 1}};
  scountInh.insert(scountInh.end(), hpm.begin(), hpm.end());
  scountInh.at(1) = {"zero", 1};  // TM cleared, same as MCOUNTINHIBIT
  setCsrFields(CsrNumber::SCOUNTINHIBIT, scountInh);

  setCsrFields(CsrNumber::SSCRATCH, {{"sscratch", xlen}});
  setCsrFields(CsrNumber::SEPC, {{"sepc", xlen}});
  setCsrFields(CsrNumber::SCAUSE, {{"CODE", xlen - 1}, {"INT", 1}});
  setCsrFields(CsrNumber::STVAL, {{"stval", xlen}});
  setCsrFields(CsrNumber::STIMECMP, {{"stimecmp", xlen}});
  setCsrFields(CsrNumber::SIE,
    {{"zero", 1}, {"SSIE", 1}, {"zero", 3}, {"STIE", 1},
     {"zero", 3}, {"SEIE", 1}, {"zero", 3}, {"LCOFIE", 1},
     {"zero", xlen - 14}});
  setCsrFields(CsrNumber::SIP,
    {{"zero", 1}, {"SSIP", 1}, {"zero", 3}, {"STIP", 1},
     {"zero", 3}, {"SEIP", 1}, {"zero", 3}, {"LCOFIP", 1},
     {"zero", xlen - 14}});

  if (rv32_)
    {
      setCsrFields(CsrNumber::STIMECMPH, {{"stimecmph", xlen}});
      setCsrFields(CsrNumber::SSTATUS,
        {{"res0", 1}, {"SIE",  1}, {"res1",  3}, {"SPIE", 1},
         {"UBE",  1}, {"res2", 1}, {"SPP",   1}, {"VS",   2},
         {"res3", 2}, {"FS",   2}, {"XS",    2}, {"res4", 1},
         {"SUM",  1}, {"MXR",  1}, {"res5", 11}, {"SD",   1}});
      setCsrFields(CsrNumber::SATP,
        {{"PPN", 22}, {"ASID", 9}, {"MODE", 1}});
      setCsrFields(CsrNumber::SENVCFG,
        {{"FIOM", 1}, {"res0", 3}, {"CBIE", 2}, {"CBCFE", 1},
         {"CBZE", 1}, {"res1", xlen - 8}});
    }
  else
    {
      setCsrFields(CsrNumber::SSTATUS,
        {{"res0",  1}, {"SIE",  1}, {"res1",  3}, {"SPIE",  1},
         {"UBE",   1}, {"res2", 1}, {"SPP",   1}, {"VS",    2},
         {"res3",  2}, {"FS",   2}, {"XS",    2}, {"res4",  1},
         {"SUM",   1}, {"MXR",  1}, {"res5", 12}, {"UXL",   2},
         {"res6", 29}, {"SD",   1}});
      setCsrFields(CsrNumber::SATP,
        {{"PPN", 44}, {"ASID", 16}, {"MODE", 4}});
      setCsrFields(CsrNumber::SENVCFG,
        {{"FIOM", 1}, {"res0",  3}, {"CBIE", 2}, {"CBCFE", 1},
         {"CBZE", 1}, {"res1", 24}, {"PMM",  2}, {"res2", xlen - 34}});
    }

  if (rv32_)
     setCsrFields(CsrNumber::SSTATEEN0, {{"C", 1}, {"FCSR", 1}, {"JVT", 1}, {"zero", 29}});
  else
     setCsrFields(CsrNumber::SSTATEEN0, {{"C", 1}, {"FCSR", 1}, {"JVT", 1}, {"zero",  61}});
}


template <typename URV>
void
CsRegs<URV>::addUserFields()
{
  constexpr unsigned xlen = sizeof(URV)*8;
  setCsrFields(CsrNumber::CYCLE, {{"cycle", xlen}});
  setCsrFields(CsrNumber::TIME, {{"time", xlen}});
  setCsrFields(CsrNumber::INSTRET, {{"instret", xlen}});
  if (rv32_)
    {
      setCsrFields(CsrNumber::CYCLEH, {{"cycleh", xlen}});
      setCsrFields(CsrNumber::TIMEH, {{"timeh", xlen}});
      setCsrFields(CsrNumber::INSTRETH, {{"instreth", xlen}});
    }

  for (unsigned i = 3; i <= 31; ++i)
    {
      CsrNumber csrNum = advance(CsrNumber::HPMCOUNTER3, i - 3);
      std::string name = "hpmcounter" + std::to_string(i);
      setCsrFields(csrNum, {{name, xlen}});
      if (rv32_)
        {
          // High register counterpart of hpmcounter.
          csrNum = advance(CsrNumber::HPMCOUNTER3H, i - 3);
          name += "h";
          setCsrFields(csrNum, {{name, xlen}});
        }
    }

  setCsrFields(CsrNumber::SRMCFG,
      {{"RCID", 12}, {"res0", 4}, {"MCID", 12}, {"res1", xlen - 28}});
}


template <typename URV>
void
CsRegs<URV>::addVectorFields()
{
  constexpr unsigned xlen = sizeof(URV)*8;
  setCsrFields(CsrNumber::VSTART, {{"vstart", xlen}});
  setCsrFields(CsrNumber::VXSAT, {{"vxsat", 1}, {"zero", xlen - 1}});
  setCsrFields(CsrNumber::VXRM, {{"vxrm", 2}, {"zero", xlen - 2}});
  setCsrFields(CsrNumber::VCSR,
    {{"vxsat", 1}, {"vxrm", 2}, {"zero", xlen - 3}});
  setCsrFields(CsrNumber::VL, {{"vl", xlen}});
  setCsrFields(CsrNumber::VTYPE,
               { {"LMUL",       3}, {"SEW",   3}, {"VTA", 1}, {"VMA", 1}, {"ALTFMT", 1},
                 {"res", xlen - 10}, {"ILL", 1} });
  setCsrFields(CsrNumber::VLENB, {{"vlenb", xlen}});
}


template <typename URV>
void
CsRegs<URV>::addFpFields()
{
  setCsrFields(CsrNumber::FFLAGS,
    {{"NX", 1}, {"UF", 1}, {"OF", 1}, {"DZ", 1}, {"NV", 1}});
  setCsrFields(CsrNumber::FRM, {{"frm", 3}});
  setCsrFields(CsrNumber::FCSR, {{"fflags", 5}, {"frm", 3}, {"res0", 24}});
}


template <typename URV>
void
CsRegs<URV>::addHypervisorFields()
{
  using Csrn = CsrNumber;
  constexpr unsigned xlen = sizeof(URV)*8;
  // TODO: fix this to compile-time fields
  setCsrFields(Csrn::HEDELEG, {{"hedeleg", xlen}});
  setCsrFields(Csrn::HIDELEG, {{"hideleg", xlen}});
  setCsrFields(Csrn::HVIP,
      {{"zero", 2}, {"VSSIP", 1}, {"zero", 3}, {"VSTIP", 1},
       {"zero", 3}, {"VSEIP", 1}, {"zero", 2}, {"LCOFIP", 1}, {"zero", xlen - 14}});
  setCsrFields(Csrn::HIE,
      {{"zero", 2}, {"VSSIE", 1}, {"zero", 3}, {"VSTIE", 1}, {"zero", 3},
       {"VSEIE", 1}, {"zero", 1}, {"SGEIE", 1}, {"zero", xlen - 14}});
  setCsrFields(Csrn::HIP,
      {{"zero", 2}, {"VSSIP", 1}, {"zero", 3}, {"VSTIP", 1}, {"zero", 3},
       {"VSEIP", 1}, {"zero", 1}, {"SGEIP", 1}, {"zero", xlen - 14}});
  setCsrFields(Csrn::HGEIE, {{"zero", 1}, {"hgeie", xlen - 1}});
  setCsrFields(Csrn::HGEIP, {{"zero", 1}, {"hgeip", xlen - 1}});

  std::vector<typename Csr<URV>::Field> hcount = {{"CY", 1}, {"TM", 1}, {"IR", 1}};
  std::vector<typename Csr<URV>::Field> hpm;
  for (unsigned i = 3; i <= 31; ++i)
    hpm.push_back({"HPM" + std::to_string(i), 1});
  hcount.insert(hcount.end(), hpm.begin(), hpm.end());
  setCsrFields(Csrn::HCOUNTEREN, hcount);
  setCsrFields(Csrn::HTIMEDELTA, {{"htimedelta", xlen}});
  setCsrFields(Csrn::HTVAL, {{"htval", xlen}});
  setCsrFields(Csrn::HTINST, {{"htinst", xlen}});

  setCsrFields(Csrn::VSTVEC, {{"MODE", 2}, {"BASE", xlen - 2}});
  setCsrFields(Csrn::VSSCRATCH, {{"sscratch", xlen}});
  setCsrFields(Csrn::VSEPC, {{"sepc", xlen}});
  setCsrFields(Csrn::VSCAUSE, {{"CODE", xlen - 1}, {"INT", 1}});
  setCsrFields(Csrn::VSTVAL, {{"stval", xlen}});
  setCsrFields(Csrn::VSTIMECMP, {{"stimecmp", xlen}});
  setCsrFields(Csrn::VSIE,
    {{"zero", 1}, {"SSIE", 1}, {"zero", 3}, {"STIE", 1},
     {"zero", 3}, {"SEIE", 1}, {"zero", 3}, 
     {"LCOFIE", 1}, {"zero", xlen - 14}});
  setCsrFields(Csrn::VSIP,
    {{"zero", 1}, {"SSIP", 1}, {"zero", 3}, {"STIP", 1},
     {"zero", 3}, {"SEIP", 1}, {"zero", 3}, 
     {"LCOFIP", 1}, {"zero", xlen - 14}});

  setCsrFields(Csrn::MTVAL2, {{"mtval2", xlen}});
  setCsrFields(Csrn::MTINST, {{"mtinst", xlen}});

  std::vector<typename Csr<URV>::Field> fields;
  if (getCsrFields(Csrn::MIP, fields))
    {
      fields.at(2) = {"VSSIP", 1};
      fields.at(6) = {"VSTIP", 1};
      fields.at(10) = {"VSEIP", 1};
      setCsrFields(Csrn::MIP, fields);
    }

  if (getCsrFields(Csrn::MIE, fields))
    {
      fields.at(2) = {"VSSIE", 1};
      fields.at(6) = {"VSTIE", 1};
      fields.at(10) = {"VSEIE", 1};
      setCsrFields(Csrn::MIE, fields);
    }

  if (rv32_)
    {
      setCsrFields(Csrn::VSTIMECMPH, {{"stimecmph", xlen}});
      setCsrFields(Csrn::HSTATUS,
        {{"res0", 5}, {"VSBE", 1}, {"GVA", 1},   {"SPV", 1},  {"SPVP", 1},
         {"HU", 1},   {"res1", 2}, {"VGEIN", 6}, {"res2", 2}, {"VTVM", 1},
         {"VTW", 1},  {"VTSR", 1}, {"res3", 9}});
      setCsrFields(Csrn::HENVCFG,
        {{"FIOM", 1}, {"res0", 3}, {"CBIE", 2}, {"CBCFE", 1}, {"CBZE", 1},
         {"res1", xlen - 8}});
      setCsrFields(Csrn::HENVCFGH,
        {{"PMM", 2}, {"res0", 28}, {"PBMTE", 1}, {"VSTCE", 1}});
      setCsrFields(Csrn::HTIMEDELTAH, {{"htimedeltah", xlen}});
      setCsrFields(Csrn::HGATP,
        {{"PPN", 22}, {"VMID", 7}, {"zero", 2}, {"MODE", 1}});
      setCsrFields(Csrn::VSSTATUS,
        {{"res0", 1}, {"SIE",  1}, {"res1",  3}, {"SPIE", 1},
         {"UBE",  1}, {"res2", 1}, {"SPP",   1}, {"VS",   2},
         {"res3", 2}, {"FS",   2}, {"XS",    2}, {"res4", 1},
         {"SUM",  1}, {"MXR",  1}, {"res5", 11}, {"SD",   1}});
      setCsrFields(Csrn::VSATP,
        {{"PPN", 22}, {"ASID", 9}, {"MODE", 1}});
    }
  else
    {
      setCsrFields(Csrn::HSTATUS,
        {{"res0", 5}, {"VSBE", 1}, {"GVA", 1},   {"SPV", 1},  {"SPVP", 1},
         {"HU", 1},   {"res1", 2}, {"VGEIN", 6}, {"res2", 2}, {"VTVM", 1},
         {"VTW", 1},  {"VTSR", 1}, {"res3", 9},  {"VSXL", 2}, {"res4", 14},
         {"HUPMM", 2}, {"res5", 14}});
      setCsrFields(Csrn::HENVCFG,
        {{"FIOM",  1}, {"res0", 3}, {"CBIE", 2}, {"CBCFE", 1}, {"CBZE", 1},
         {"res1", 24}, {"PMM", 2}, {"res2", 27}, {"ADUE",  1}, {"PBMTE", 1},
         {"VSTCE", 1}});
      setCsrFields(Csrn::HGATP,
        {{"PPN", 44}, {"VMID", 14}, {"zero", 2}, {"MODE", 4}});
      setCsrFields(Csrn::VSSTATUS,
        {{"res0",  1}, {"SIE",  1}, {"res1",  3}, {"SPIE",  1},
         {"UBE",   1}, {"res2", 1}, {"SPP",   1}, {"VS",    2},
         {"res3",  2}, {"FS",   2}, {"XS",    2}, {"res4",  1},
         {"SUM",   1}, {"MXR",  1}, {"res5", 12}, {"UXL",   2},
         {"res6", 29}, {"SD",   1}});
      setCsrFields(Csrn::VSATP,
        {{"PPN", 44}, {"ASID", 16}, {"MODE", 4}});
    }
  if (rv32_)
    {
       setCsrFields(CsrNumber::HSTATEEN0, {{"C", 1}, {"FCSR", 1}, {"JVT", 1}, {"zero", 29}});
       setCsrFields(CsrNumber::HSTATEEN0H, {{"zero", 25}, {"CNTXT", 1}, {"IMSIC", 1}, {"AIA", 1},
                                           {"CSRIND",1}, {"zero",  1},{"ENVCFG",1}, {"SEO", 1}});
       // no fields defined yet for Hstateen1,2,3
       setCsrFields(CsrNumber::HSTATEEN1H, {{"zero", 31}, {"SEO", 1}});
       setCsrFields(CsrNumber::HSTATEEN2H, {{"zero", 31}, {"SEO", 1}});
       setCsrFields(CsrNumber::HSTATEEN3H, {{"zero", 31}, {"SEO", 1}});
    }
  else
    {
       setCsrFields(CsrNumber::HSTATEEN0, {{"C", 1}, {"FCSR", 1}, {"JVT", 1}, {"zero",  54}, {"CNTXT",1},
                                           {"IMSIC", 1},{"AIA",1}, {"CSRIND",1}, {"zero",1}, {"ENVCFG",1}, {"SEO",  1}});
       setCsrFields(CsrNumber::HSTATEEN1, {{"zero", 63}, {"SEO", 1}});
       setCsrFields(CsrNumber::HSTATEEN2, {{"zero", 63}, {"SEO", 1}});
       setCsrFields(CsrNumber::HSTATEEN3, {{"zero", 63}, {"SEO", 1}});
    }
}


template <typename URV>
void
CsRegs<URV>::addAiaFields()
{
  using Csrn = CsrNumber;
  constexpr unsigned xlen = sizeof(URV)*8;

  setCsrFields(Csrn::MTOPEI,
      {{"prio", 11}, {"identity", 11}, {"zero", xlen - 22}});
  setCsrFields(Csrn::STOPEI,
      {{"prio", 11}, {"identity", 11}, {"zero", xlen - 22}});
  setCsrFields(Csrn::VSTOPEI,
      {{"prio", 11}, {"identity", 11}, {"zero", xlen - 22}});
  setCsrFields(Csrn::MTOPI,
      {{"iprio", 8}, {"zero", 8}, {"iid", 12}, {"zero", xlen - 28}});
  setCsrFields(Csrn::STOPI,
      {{"iprio", 8}, {"zero", 8}, {"iid", 12}, {"zero", xlen - 28}});
  setCsrFields(Csrn::VSTOPI,
      {{"iprio", 8}, {"zero", 8}, {"iid", 12}, {"zero", xlen - 28}});
  setCsrFields(Csrn::MVIP,
      {{"zero", 1}, {"ssip", 1}, {"zero", 3}, {"stip", 1},
       {"zero", 3}, {"seip", 1}, {"zero", 3}, {"lcof", 1},
       {"interrupts", xlen - 14}});
  setCsrFields(Csrn::MVIEN,
      {{"zero", 1}, {"ssip", 1}, {"zero", 7}, {"seip", 1},
       {"zero", 3}, {"lcof", 1}, {"interrupts", xlen - 14}});
  setCsrFields(Csrn::MISELECT,
      {{"select", xlen}});
  setCsrFields(Csrn::SISELECT,
      {{"select", xlen}});
  setCsrFields(Csrn::VSISELECT,
      {{"select", xlen}});
  setCsrFields(Csrn::HVICTL,
      {{"iprio", 8}, {"ipriom", 1}, {"dpr", 1}, {"zero", 6}, {"iid", 12}, {"zero", 2}, {"vti", 1}, {"zero", xlen - 31}});
  setCsrFields(Csrn::HVIEN,
      {{"zero", 13}, {"lcofip", 1}, {"zero", xlen - 14}});
  setCsrFields(Csrn::HVIPRIO1,
      {{"prio", xlen}});
  setCsrFields(Csrn::HVIPRIO2,
      {{"prio", xlen}});
}

template <typename URV>
void
CsRegs<URV>::addDebugFields()
{
  using Csrn = CsrNumber;
  constexpr unsigned xlen = sizeof(URV)*8;

  setCsrFields(Csrn::TSELECT,
      {{"select", xlen}});
  setCsrFields(Csrn::TDATA1,
      {{"data", xlen - 5}, {"dmode", 1}, {"ttype", 4}});
  setCsrFields(Csrn::TDATA2,
      {{"data", xlen}});
  setCsrFields(Csrn::TCONTROL,
      {{"zero", 3}, {"mte", 1}, {"zero", 3}, {"mpte", 1}, {"zero", xlen - 8}});

  // data is bits 31:0. On RV64 the upper half is hardwired 0.
  if (rv32_)
    setCsrFields(Csrn::SCONTEXT, {{"data", 32}});
  else
    setCsrFields(Csrn::SCONTEXT, {{"data", 32}, {"zero", xlen - 32}});

  // hcontext field is bits 13:0. hcontext CSR aliases it.
  setCsrFields(Csrn::MCONTEXT, {{"hcontext", 14}, {"zero", xlen - 14}});
  setCsrFields(Csrn::HCONTEXT, {{"hcontext", 14}, {"zero", xlen - 14}});

  setCsrFields(Csrn::DCSR,
      {{"prv", 2}, {"step", 1}, {"nmip", 1}, {"mprven", 1}, {"v", 1}, {"cause", 3}, {"stoptime", 1}, {"stopcount", 1}, {"stepie", 1}, {"ebreaku", 1},{"ebreaks", 1}, {"zero", 1}, {"ebreakm", 1}, {"ebreakvu", 1}, {"ebreakvs", 1}, {"zero", 1},{"cetrig", 1}, {"zero", 4}, {"extcause", 3}, {"zero", 1}, {"debugver", 4}});

  if (rv32_)
    {
      setCsrFields(Csrn::TINFO,
          {{"info", 16}, {"zero", 8}, {"version", 8}});
    }
  else
    {
      setCsrFields(Csrn::TINFO,
          {{"info", 16}, {"zero", 8}, {"version", 8}, {"zero", xlen - 32}});
    }
}


template <typename URV>
void
CsRegs<URV>::hyperWrite(Csr<URV>* csr)
{
  if (not hyperEnabled_)
    return;

  auto num = csr->getNumber();
  auto value = csr->read();

  auto hip = getImplementedCsr(CsrNumber::HIP);
  auto hie = getImplementedCsr(CsrNumber::HIE);
  auto hvip = getImplementedCsr(CsrNumber::HVIP);
  auto mip = getImplementedCsr(CsrNumber::MIP);
  auto vsip = getImplementedCsr(CsrNumber::VSIP);
  auto vsie = getImplementedCsr(CsrNumber::VSIE);
  auto hideleg = getImplementedCsr(CsrNumber::HIDELEG);
  auto mideleg = getImplementedCsr(CsrNumber::MIDELEG);
  auto hvien = getImplementedCsr(CsrNumber::HVIEN);

  bool hipUpdated = num == CsrNumber::HIP;
  URV hieMask = 0x1444; // SGEIE, VSEIE, VSTIE and VSSIE.

  auto updateCsr = [this](Csr<URV>* csr, URV val, bool write) {
    if (csr and csr->read() != val)
      {
        auto prev = csr->read();
        if (write)
          csr->write(val);
        else
          csr->poke(val);
        if (prev != csr->read())
          recordWrite(csr->getNumber());
      }
  };

  if (num == CsrNumber::HIDELEG or num == CsrNumber::HVIEN)
    {
      assert(hideleg);
      // Where both hideleg & hvien is zero vsip/vsie are read only zero. Effects of
      // hideleg on bits 0 to 12 is shifted by 1.
      URV mask = (hideleg->read() & 0x1fff) >> 1;  // HIDELEG affects bits 0 to 12.
      if (hvien)
        mask |= hvien->read() & ~URV(0x1fff); // HVIEN affects bits 13 to 63.
      updateVsieVsipMasks();
    }
  else if (num == CsrNumber::MIP)
    {
      // Updating MIP is reflected into HIP for bit 2. (VSIP aliasing is in readVsip).
      URV val = mip->read();
      URV mask = 0x4; // Bit 2
      if (hip)
        {
          hip->poke((val & mask) | (hip->read() & ~mask));
          hipUpdated = true;
        }

      // FIXME: could reflect bits 13-63
    }
  else if (num == CsrNumber::HVIP)
    {
      // Writing HVIP is reflected into bit 2 (VSSIP) of HIP.
      if (hip)
	{
          URV hipMask = 0x4;  // Mask of bit reflected into HIP.
	  hip->poke((hip->read() & ~hipMask) | (value & hipMask));
          hipUpdated = true;
	}
    }
  else if (num == CsrNumber::HGEIP or num == CsrNumber::HGEIE or
           num == CsrNumber::HSTATUS)
    {
      // Updating HGEIP or HSTATUS.VGEIN is reflected in HIP
      if (hip)
        hipUpdated = true;
    }
  else if (num == CsrNumber::VSIP)
    {
      // Updating VSIP injects values into writeable bits of HIP
      if (hip)
        {
          // VSIP bits 5 and 9 are read only. Only bit 2 affects HIP.
	  if (hideleg)
	    {
              URV hipMask = URV(0x4) & hideleg->read(); // Where HIP will be updated.
              URV newVal = (hip->read() & ~hipMask) | (sInterruptToVs(value) & hipMask);
              hip->write(newVal);
	    }
	  else
	    hip->write(value);
          hipUpdated = true;
        }
      // It may also alias bits 13-63 of HVIP or bits 13-63 of SIP/HVIP.
      // Bits 13-63 of VSIP is not aliasing with HIP.
      if (hvip)
        {
          URV mask = ~URV(0x1fff);  // Bits to be updated in SIP/HVIP
          if (hideleg)
            mask &= hideleg->read();
          if (vsip)
            mask &= vsip->getWriteMask();

          URV sip; readSip(sip);
          URV val = (value & mask) | (sip & ~mask);
          if (sip != val)
            writeSip(val);

          mask = ~URV(0x1fff);
          if (vsip)
            mask &= vsip->getWriteMask();
          if (hideleg and hvien)
            mask &= ~hideleg->read() & hvien->read();
          updateCsr(hvip, (value & mask) | (hvip->read() & ~mask), false /*poke*/);
        }
    }

  if (hipUpdated)
    {
      // Writing HIP changes bit VSSIP in HVIP.
      if (hvip and num != CsrNumber::HVIP)
        {
          URV mask = 0x4; // Bit VSSIP
          URV newVal = (hip->read() & mask) | (hvip->read() & ~mask);
          updateCsr(hvip, newVal, false /*poke*/);
        }

      // Updating HIP is reflected in MIP. Of the bits copied, only VSSIP is writable (an
      // alias of hvip.VSSIP). SGEIP, VSEIP and VSTIP are read-only and computed from other
      // CSRs, so a change of one of them is not a write of MIP.
      if (mip and num != CsrNumber::MIP)
        {
          URV hipVal = 0;
          readHip(hipVal);
          URV prev = mip->read();
          mip->poke((prev & ~hieMask) | (hipVal & hieMask));
          URV vssipMask = 0x4;
          if ((prev ^ mip->read()) & vssipMask)
            recordWrite(CsrNumber::MIP);
        }
    }

  // Changing HIDELEG/HVIEN may make some bits of VSIE readable. Update their values.
  if ((num == CsrNumber::HIDELEG or num == CsrNumber::HVIEN))
    {
      assert(hideleg);
      if (vsie)
        {
          // Bits below 13
          URV low13Mask = 0x1fff;
          URV orig = vsie->read();
          URV mask = 0x222 & (hideleg->read() >> 1);
          URV low13 = (orig & ~mask) | ((hie->read() >> 1) & mask);

          mask = ~low13Mask; // Bits 13 to 63
          URV high = orig & mask;
          if (not hvien)
            {
              mask &= hideleg->read();
              high = (orig & ~mask) | (hie->read() & mask);
            }
          else
            {
              // Sec. 6.3.2 of interrupt spec.
              auto sie = getImplementedCsr(CsrNumber::SIE);
              mask &= hideleg->read() | hvien->read();
              // Put SIE where HIDELEG is 1.
              high = (orig & ~mask) | (sie->read() & hideleg->read() & mask);
              // Or put original where HIDELEG is 0 and HVIEN is 1.
              high |= (orig & mask) & ~hideleg->read() & hvien->read(); // Keep orig where 
            }
          updateCsr(vsie, (low13 & low13Mask) | (high & ~low13Mask), true /*write*/);
        }
      return;
    }

  auto mie = getImplementedCsr(CsrNumber::MIE);
  if (num == CsrNumber::HIE)
    {
      // Updating HIE is reflected into MIE/VSIE.
      URV val = hie->read() & hieMask;
      URV mieVal = (mie->read() & ~hieMask) | val;
      if (hideleg)
        val &= hideleg->read();
      updateCsr(mie, mieVal, false /*poke*/);
      updateCsr(vsie, (vsie->read() & ~URV(0x1fff)) | vsInterruptToS(val), true /*write*/);
    }
  else if (num == CsrNumber::MIE)
    {
      // Updating MIE is reflected into aliased bits of HIE in bits 0-12.
      URV val = (mie->read() & hieMask);
      URV hieVal = val | (hie->read() & ~hieMask);
      updateCsr(hie, hieVal, false /*poke*/);

      // Updating MIE is refelected into aliased bits of VSIE.
      URV mask = hideleg->read() & mideleg->read();
      val = mie->read();
      val = (sInterruptToVs(vsie->value()) & ~mask) | (val & mask);
      updateCsr(vsie, vsInterruptToS(val), true /*write*/);
    }
  else if (num == CsrNumber::VSIE)
    {
      // Bits 0-12 are aliasing with MIE/HIE.
      URV mask = URV(0x1fff);
      if (hideleg)
        mask &= hideleg->read();
      URV val = sInterruptToVs(vsie->read());
      URV mieVal = (mie->read() & ~mask) | (val & mask);
      updateCsr(mie, mieVal, false /*poke*/);

      URV hieVal = (hie->read() & ~mask) | (val & mask);
      updateCsr(hie, hieVal, false /*poke*/);

      // Bits 13-63 are aliasing with SIE.
      URV sie; readSie(sie);
      mask = ~URV(0x1fff);
      if (hideleg)
        mask &= hideleg->read();
      val = (sie & ~mask) | (val & mask);
      if (sie != val)
        writeSie(val);
    }
}


template <typename URV>
void
CsRegs<URV>::hyperPoke(Csr<URV>* csr)
{
  if (not hyperEnabled_)
    return;

  auto num = csr->getNumber();
  auto value = csr->read();

  auto hip = getImplementedCsr(CsrNumber::HIP);
  auto hie = getImplementedCsr(CsrNumber::HIE);
  auto hvip = getImplementedCsr(CsrNumber::HVIP);
  auto mip = getImplementedCsr(CsrNumber::MIP);
  auto vsip = getImplementedCsr(CsrNumber::VSIP);
  auto vsie = getImplementedCsr(CsrNumber::VSIE);
  auto hideleg = getImplementedCsr(CsrNumber::HIDELEG);
  auto mideleg = getImplementedCsr(CsrNumber::MIDELEG);
  auto hvien = getImplementedCsr(CsrNumber::HVIEN);

  bool hipUpdated = num == CsrNumber::HIP;
  URV hieMask = 0x1444; // SGEIE, VSEIE, VSTIE and VSSIE.

  if (num == CsrNumber::HIDELEG or num == CsrNumber::HVIEN)
    {
      assert(hideleg);
      // Where both hideleg & hvien is zero vsip/vsie are read only zero. Effects of
      // hideleg on bits 0 to 12 is shifted by 1.
      URV mask = (hideleg->read() & 0x1fff) >> 1;  // HIDELEG affects bits 0 to 12.
      if (hvien)
        mask |= hvien->read() & ~URV(0x1fff); // HVIEN affects bits 13 to 63.
      updateVsieVsipMasks();
    }
  else if (num == CsrNumber::MIP)
    {
      // Updating MIP is reflected into HIP for bit 2. (VSIP aliasing is in readVsip).
      URV val = mip->read();
      URV mask = 0x4; // Bit 2
      if (hip)
        {
          hip->poke((val & mask) | (hip->read() & ~mask));
          hipUpdated = true;
        }

      // FIXME: could reflect bits 13-63
    }
  else if (num == CsrNumber::HIP)
    {
      // Updating HIP is reflected into MIP for low 12 bits. (VSIP aliasing is in readVsip).
      URV val = 0;
      readHip(val);
      URV mask = hieMask;
      if (mip)
        mip->poke((val & mask) | (mip->read() & ~mask));
    }
  else if (num == CsrNumber::HVIP)
    {
      // Writing HVIP is reflected into bit 2 (VSSIP) of HIP.
      if (hip)
	{
          URV hipMask = 0x4;  // Mask of bit reflected into HIP.
	  hip->poke((hip->read() & ~hipMask) | (value & hipMask));
          hipUpdated = true;
	}
    }
  else if (num == CsrNumber::HGEIP or num == CsrNumber::HGEIE or
           num == CsrNumber::HSTATUS)
    {
      // Updating HGEIP or HSTATUS.VGEIN is reflected in HIP
      if (hip)
        hipUpdated = true;
    }
  else if (num == CsrNumber::VSIP)
    {
      // Updating VSIP injects values into writeable bits of HIP
      if (hip)
        {
          // VSIP bits 5 and 9 are read only. Only bit 2 affects HIP.
	  if (hideleg)
	    {
              URV hipMask = URV(0x4) & hideleg->read(); // Where HIP will be updated.
              URV newVal = (hip->read() & ~hipMask) | (sInterruptToVs(value) & hipMask);
              hip->poke(newVal);
	    }
	  else
	    hip->poke(value);
          hipUpdated = true;
        }
      // It may also alias bits 13-63 of HVIP or bits 13-63 of SIP/HVIP.
      // Bits 13-63 of VSIP is not aliasing with HIP.
      if (hvip)
        {
          URV mask = ~URV(0x1fff);  // Bits to be updated in SIP/HVIP
          if (hideleg)
            mask &= hideleg->read();
          if (vsip)
            mask &= vsip->getWriteMask();

          URV sip; readSip(sip);
          URV val = (value & mask) | (sip & ~mask);
          if (sip != val)
            writeSip(val, false);

          mask = ~URV(0x1fff);
          if (hideleg and hvien)
            mask &= ~hideleg->read() & hvien->read();
          hvip->poke((value & mask) | (hvip->read() & ~mask));
        }
    }

  if (hipUpdated)
    {
      // Writing HIP changes bit VSSIP in HVIP.
      if (hvip and num != CsrNumber::HVIP)
        {
          URV mask = 0x4; // Bit VSSIP
          URV newVal = (hip->read() & mask) | (hvip->read() & ~mask);
          hvip->poke(newVal);
        }

      // Updating HIP is reflected in MIP.
      if (mip and num != CsrNumber::MIP)
        {
          URV hipVal = 0;
          readHip(hipVal);
          URV newVal = (mip->read() & ~hieMask) | (hipVal & hieMask);
          mip->poke(newVal);
        }
    }

  // Changing HIDELEG/HVIEN may make some bits of VSIE readable. Update their values.
  if ((num == CsrNumber::HIDELEG or num == CsrNumber::HVIEN))
    {
      assert(hideleg);
      if (vsie)
        {
          // Bits below 13
          URV low13Mask = 0x1fff;
          URV orig = vsie->read();
          URV mask = 0x222 & (hideleg->read() >> 1);
          URV low13 = (orig & ~mask) | ((hie->read() >> 1) & mask);

          mask = ~low13Mask; // Bits 13 to 63
          URV high = orig & mask;
          if (not hvien)
            {
              mask &= hideleg->read();
              high = (orig & ~mask) | (hie->read() & mask);
            }
          else
            {
              // Sec. 6.3.2 of interrupt spec.
              auto sie = getImplementedCsr(CsrNumber::SIE);
              mask &= hideleg->read() | hvien->read();
              // Put SIE where HIDELEG is 1.
              high = (orig & ~mask) | (sie->read() & hideleg->read() & mask);
              // Or put original where HIDELEG is 0 and HVIEN is 1.
              high |= (orig & mask) & ~hideleg->read() & hvien->read(); // Keep orig where 
            }
          vsie->poke((low13 & low13Mask) | (high & ~low13Mask));
        }
      return;
    }

  auto mie = getImplementedCsr(CsrNumber::MIE);
  if (num == CsrNumber::HIE)
    {
      // Updating HIE is reflected into MIE/VSIE.
      URV val = hie->read() & hieMask;
      URV mieVal = (mie->read() & ~hieMask) | val;
      if (hideleg)
        val &= hideleg->read();
      if (mie)
        mie->poke(mieVal);
      if (vsie)
	{
	  if (hideleg)
	    val &= hideleg->read();
          vsie->poke((vsie->read() & ~URV(0x1fff)) | vsInterruptToS(val));
	}
    }
  else if (num == CsrNumber::MIE)
    {
      // Updating MIE is reflected into aliased bits of HIE in bits 0-12.
      URV val = (mie->read() & hieMask);
      URV hieVal = val | (hie->read() & ~hieMask);
      if (hie)
        hie->poke(hieVal);
      if (vsie)
        {
          // Updating MIE is refelected into aliased bits of VSIE.
          URV mask = hideleg->read() & mideleg->read();
          val = mie->read();
          val = (sInterruptToVs(vsie->value()) & ~mask) | (val & mask);
          vsie->poke(vsInterruptToS(val));
        }
    }
  else if (num == CsrNumber::VSIE)
    {
      // Bits 0-12 are aliasing with MIE/HIE.
      URV mask = URV(0x1fff);
      if (hideleg)
        mask &= hideleg->read();
      URV val = sInterruptToVs(vsie->read());
      URV mieVal = (mie->read() & ~mask) | (val & mask);
      if (mie)
        mie->poke(mieVal);

      URV hieVal = (hie->read() & ~mask) | (val & mask);
      if (hie)
        hie->poke(hieVal);

      // Bits 13-63 are aliasing with SIE.
      URV sie; readSie(sie);
      mask = ~URV(0x1fff);
      if (hideleg)
        mask &= hideleg->read();
      val = (sie & ~mask) | (val & mask);
      if (sie != val)
        writeSie(val, false);
    }
}


template <typename URV>
bool
CsRegs<URV>::isCustomCsr(CsrNumber num) const
{
  auto n = unsigned(num);      // CSR number is 12-bit.
  assert((n >> 14) == 0);

  unsigned top2 = (n >> 10) & 3;   // Bits 11:10

  if (top2 == 0)   // Top 2 bits are 0. Not custom.
    return false;
  
  unsigned bits98 = (n >> 8) & 3;   // Bits 9:8
  unsigned bits76 = (n >> 6) & 3;   // Bits 7:6

  if (bits98 == 0)
    {
      if (top2 == 2)
        return true;
      if (top2 == 3 and bits76 == 3)
        return true;
      return false;
    }

  return bits76 == 3;
}


template <typename URV>
bool
CsRegs<URV>::isStateEnabled(CsrNumber num, PrivilegeMode pm, bool vm) const
{
  if (not stateenOn_)
    return true;

  unsigned offset = 0;      // Index of controlling *STATEEN* reg (0, 1, 2, or 3).

  // Determine which bits must be 1 in the controlling *STATEEN* register.
  Mstateen0Fields rseb;  // Required state eneable bits, initially all zero.

  using CN = CsrNumber;

  if (isCustomCsr(num))
    rseb.bits_.C = 1;
  else if (num == CN::SRMCFG)
    rseb.bits_.SRMCFG = 1;
  if (num == CN::HCONTEXT or num == CN::SCONTEXT or num == CN::MSCONTEXT)
    rseb.bits_.CONTEXT = 1;
  else if (num == CN::SISELECT or
           num == CN::SIREG   or num == CN::SIREG2  or num == CN::SIREG3  or
           num == CN::SIREG4  or num == CN::SIREG5  or num == CN::SIREG6  or
           num == CN::VSISELECT or
           num == CN::VSIREG  or num == CN::VSIREG2 or num == CN::VSIREG3 or
           num == CN::VSIREG4 or num == CN::VSIREG5 or num == CN::VSIREG6)
    {
      // The CSRIND bit (60) gates the siselect/sireg* indirect-access mechanism
      // per the privileged spec.  This applies regardless of whether ACLIC or
      // IMSIC is implemented.
      rseb.bits_.CSRIND = 1;

      auto isSireg = (num == CN::SIREG  or num == CN::SIREG2 or num == CN::SIREG3 or
                      num == CN::SIREG4 or num == CN::SIREG5 or num == CN::SIREG6);
      auto isVsireg = (num == CN::VSIREG  or num == CN::VSIREG2 or num == CN::VSIREG3 or
                       num == CN::VSIREG4 or num == CN::VSIREG5 or num == CN::VSIREG6);
      if (isSireg and not vm)
        {
          URV select = 0;
          if (peek(CN::SISELECT, select, false))
            {
              if (select >= 0x30 and select <= 0x3f)
                rseb.bits_.AIA = 1;  // Sections 2.5 and 5.4.1 of AIA
              if (select >= 0x70 and select <= 0xff)
                {
                  // eip[k]/eie[k] (0x80/0xC0) and IMSIC registers (0x70-0xFF).
                  // When ACLIC is present IMSIC is absent and bit 58 is RO-zero;
                  // use ACLIC bit (53) instead so S-mode access can be enabled.
                  if (aclic_)
                    rseb.bits_.ACLIC = 1;
                  else if (imsic_)
                    rseb.bits_.IMSIC = 1;
                }
              if (select >= 0x1000 and select <= 0x10ff and aclic_)
                rseb.bits_.ACLIC = 1;  // acliciprio[k] and aclicsourcecfg[k]
              if (select >= 0x200 and select <= 0x2ff)
                rseb.bits_.CTR = 1;  // CTR logical entries (ctrsource/ctrtarget/ctrdata)
            }
        }
      if ((isSireg and vm) or isVsireg)
        {
          URV select = 0;
          if (peek(CN::VSISELECT, select, false))
            {
              // Only sireg/vsireg reach IMSIC state. sireg2-sireg6 with vsiselect in
              // 0x70-0xFF are inaccessible whatever mstateen0.IMSIC holds: only CSRIND
              // overrides that rule (AIA CSRs.adoc, aia#103). The bit is required where the
              // hart has an IMSIC (whose state it enables) or an ACLIC (the ACLIC
              // specification, not modelled here, governs its VS-level access). With neither
              // there is no IMSIC state, which Smstateen does not affect.
              if (select >= 0x70 and select <= 0xff and (num == CN::SIREG or num == CN::VSIREG)
                  and (imsic_ or aclic_))
                rseb.bits_.IMSIC = 1;
              if (select >= 0x200 and select <= 0x2ff)
                rseb.bits_.CTR = 1;  // CTR logical entries (ctrsource/ctrtarget/ctrdata)
            }
        }
    }
  else if (num == CN::SCTRCTL or num == CN::VSCTRCTL or num == CN::SCTRDEPTH or
           num == CN::SCTRSTATUS)
    rseb.bits_.CTR = 1;
  else if (num == CN::MISELECT or num == CN::MIREG or num == CN::MIREG2 or
	   num == CN::MTOPEI or num == CN::MTOPI or
	   num == CN::MVIEN or num == CN::MVIP or num == CN::MIDELEGH or num == CN::MIEH or
	   num == CN::MVIENH or num == CN::MVIPH or num == CN::MIPH)
    rseb.bits_.IMSIC = 1;
  else if (num == CN::STOPEI or num == CN::VSTOPEI)
    {
      // ACLIC and IMSIC are mutually exclusive.  When ACLIC is present, bit 58
      // (IMSIC) is RO-zero, making stopei inaccessible; use bit 53 (ACLIC) instead.
      // With neither an IMSIC nor an ACLIC there is no state for the bit to enable.
      if (aclic_ and num == CN::STOPEI)
        rseb.bits_.ACLIC = 1;
      else if (imsic_ or aclic_)
        rseb.bits_.IMSIC = 1;
    }
  if (num == CN::SIPH or num == CN::SIEH or num == CN::STOPI or num == CN::HIDELEGH or
      num == CN::HVIEN or num == CN::HVIENH or num == CN::HVIPH or num == CN::HVICTL or
      num == CN::HVIPRIO1 or num == CN::HVIPRIO1H or num == CN::HVIPRIO2 or
      num == CN::HVIPRIO2H or num == CN::VSIPH or num == CN::VSIEH or num == CN::VSTOPI)
    rseb.bits_.AIA = 1;
  else if (num == CN::HENVCFG or num == CN::HENVCFGH or num == CN::SENVCFG)
    {
      rseb.bits_.ENVCFG = 1;
    }
  else if (num >= CN::HSTATEEN0 and num <= CN::HSTATEEN3)
    {
      rseb.bits_.SEO = 1;
      offset = unsigned(num) - unsigned(CN::HSTATEEN0);
    }
  else if (num >= CN::HSTATEEN0H and num <= CN::HSTATEEN3H)
    {
      rseb.bits_.SEO = 1;
      offset = unsigned(num) - unsigned(CN::HSTATEEN0H);
    }
  else if (num >= CN::SSTATEEN0 and num <= CN::SSTATEEN3)
    {
      rseb.bits_.SEO = 1;
      offset = unsigned(num) - unsigned(CN::SSTATEEN0);
    }
  else if (num == CN::SSPCS or num == CN::SIJT or
           num == CN::SITHRESHOLD or num == CN::SISTATUS or
           num == CN::STOPSI)
    rseb.bits_.ACLIC = 1;
  else if (num == CN::HEDELEGH)
    rseb.bits_.P1P13 = 1;

  uint64_t mask = rseb.value_;  // Bits that must be on in controlling *STATEEN* register.
  if (mask == 0)
    return true;  // CSR not affected by STATEEN

  // Determine controlling *STATEEN* CSR number.
  CN ccsrn = CN::MSTATEEN0, ccsrnh = CN::MSTATEEN0H;
  if (pm == PrivilegeMode::User and superEnabled_)  // Without S, mstateen controls U.
    ccsrn = CN::SSTATEEN0;
  else if (vm)
    {
      ccsrn = CN::HSTATEEN0;
      ccsrnh = CN::HSTATEEN0H;
    }

  ccsrn = advance(ccsrn, offset);
  auto ccsr = getImplementedCsr(ccsrn);
  if (not ccsr)
    return true;  // Controlling register is not implemented.

  // Obtain controlling CSR (or pair of CSRS for rv32) value.
  uint64_t value = ccsr->read();
  value = adjustHstateenValue(ccsrn, value);        // No-op unless HSTATEEN
  value = adjustSstateenValue(ccsrn, value, vm);    // No-op unless SSTATEEN

  if (rv32_ and pm != PrivilegeMode::User)   // SSTATEEN has no high CSR
    {
      ccsrnh = advance(ccsrnh, offset);
      auto ccsrh = getImplementedCsr(ccsrnh);
      assert(ccsrh);
      uint64_t highVal = ccsrh->read();
      highVal = adjustHstateenValue(ccsrnh, highVal);       // No-op unless HSTATEEN
      highVal = adjustSstateenValue(ccsrnh, highVal, vm);   // No-op unless SSTATEEN
      value |= highVal << 32;
    }

  return (value & mask) == mask;
}


template <typename URV>
void
CsRegs<URV>::updateLcofMask()
{
  using CN = CsrNumber;

  // Bit 13 is writable whenever Sscofpmf and AIA are on. Smcdeleg requires it when
  // MENVCFG.CDE=1. With CDE=0 Smcdeleg appears not implemented, and the AIA leaves the
  // bit to the implementation, which keeps it writable as it does without Smcdeleg.
  bool lcofOn = cofEnabled_ and aiaEnabled_;
  URV lcofMask = URV(1) << URV(InterruptCause::LCOF);

  for ( auto csrn : { CN::MVIP, CN::MVIEN } )
    {
      auto csr = getImplementedCsr(csrn);
      if (csr)
	{
	  if (lcofOn)
	    {
	      // SET LCOF bit in in write mask (enable wrting).
	      csr->setWriteMask((csr->getWriteMask() | lcofMask));
	    }
	  else
	    {
	      // Clear LCOF bit in value and in mask (disable writing).
	      csr->poke(csr->read() & ~lcofMask);
	      csr->setWriteMask((csr->getWriteMask() & ~lcofMask));
	    }
	}
    }

  if (not hyperEnabled_)
    return;

  for ( auto csrn : { CN::HVIP, CN::HVIEN } )
    {
      auto csr = getImplementedCsr(csrn);
      if (csr)
	{
	  if (lcofOn)
	    {
	      // SET LCOF bit in in write mask (enable wrting).
	      csr->setWriteMask((csr->getWriteMask() | lcofMask));
	    }
	  else
	    {
	      // Clear LCOF bit in value and in mask (disable writing).
	      csr->poke(csr->read() & ~lcofMask);
	      csr->setWriteMask((csr->getWriteMask() & ~lcofMask));
	    }
	}
    }

  updateVsieVsipMasks();
}


template <typename URV>
void
CsRegs<URV>::updateVsieVsipMasks()
{
  using CN = CsrNumber;

  auto hideleg = getImplementedCsr(CsrNumber::HIDELEG);
  auto hvien = getImplementedCsr(CsrNumber::HVIEN);

  URV mask = 0;  // Mask of writable bits of VSIP/VSIE

  if (hideleg)
    {
      mask = (hideleg->read() & 0x1fff) >> 1;   // HIDELEG shifted affets bits 0 to 12.
      mask |= hideleg->read() & ~URV(0x1fff);   // HIDELEG affects bits 13 to 63.
    }

  URV lcofMask = URV(1) << URV(InterruptCause::LCOF);
  bool lcofOn = cofEnabled_ and aiaEnabled_;

  if (hvien)
    {
      mask |= hvien->read() & ~URV(0x1fff);  // HVIEN affects bits 13 to 63.

      // LCOF is writable in VSIE/VSIP either through delegation (HIDELEG bit 13 set: VSIE/VSIP
      // alias SIE/SIP, priv spec hypervisor.adoc L1277-L1284, norm:vsip_vsie_lcofi) or as a
      // virtual interrupt (HVIEN bit 13 set). HVIEN must not mask off a delegated LCOF.
      if (not lcofOn)
        mask &= ~lcofMask;
      else if (hvien->read() & lcofMask)
        mask |= lcofMask;
    }

  for (auto csrn : { CN::VSIE, CN::VSIP } )
    {
      auto csr = getImplementedCsr(csrn);
      if (not csr)
        continue;

      // If LCOF bit changes from writable to non-writable, we clear it before changing
      // the mask.
#if 0
      if ((csr->getWriteMask() & ~mask) & lcofMask)
        csr->poke(csr->read() & ~lcofMask);
#endif

      csr->setWriteMask(mask);
      csr->setReadMask(mask);
    }

  // HVIP bits 13-63 must be writable wherever the corresponding HVIEN bit is
  // writable. RISC-V AIA, "Virtual interrupts for VS level": "If such a bit in
  // hvien is read-only zero ..., the same bit should be read-only zero in hvip.
  // All other bits for interrupts 13-63 must be writable in hvip." Bits 12:0 of
  // hvip keep their H-extension definition (0x444: VSEIP/VSTIP/VSSIP).
  if (auto hvip = getImplementedCsr(CN::HVIP); hvip and hvien)
    {
      URV hvipMask = URV(0x444) | (hvien->getWriteMask() & ~URV(0x1fff));
      hvip->setWriteMask(hvipMask);
      hvip->setPokeMask(hvipMask);
    }
}


template <typename URV>
bool
CsRegs<URV>::virtTimerExpired() const
{
  using CN = CsrNumber;

  if (not henvcfgStce())
    return false;

  auto htimedelta = getImplementedCsr(CN::HTIMEDELTA);
  auto vstimecmp = getImplementedCsr(CN::VSTIMECMP);

  if (not htimedelta  or  not vstimecmp)
    return false;

  // The TIME CSR is tied to the hart's time even when it is not implemented (reads of it are
  // then emulated in M-mode), and vstimecmp is compared with that time, so read it with findCsr.
  auto time = findCsr(CN::TIME);
  if (not time)
    return false;
  uint64_t timeVal = time->read();
  if (rv32_)
    {
      auto timeh = findCsr(CN::TIMEH);
      if (not timeh)
        return false;
      timeVal = ((timeVal << 32) >> 32) | (uint64_t(timeh->read()) << 32);
    }

  return timeVal + read64(CN::HTIMEDELTA) >= read64(CN::VSTIMECMP);
}


template <typename URV>
void
CsRegs<URV>::markHighLowPair(CsrNumber hn, CsrNumber ln)
{
  assert(hn != ln);

  auto high = findCsr(hn);
  auto low = findCsr(ln);

  assert(high);
  assert(low);

  assert(not high->isHighHalf() and not high->isLowHalf());
  assert(not low->isHighHalf() and not low->isLowHalf());

  high->markAsHighHalf(ln);
  low->markAsLowHalf(hn);
}


template <typename URV>
bool
CsRegs<URV>::read64(CsrNumber num, uint64_t& value) const
{
  auto csr = getImplementedCsr(num);
  if (not csr)
    return false;

  value = csr->read();

  if (not rv32_)
    return true;

  CsrNumber hnum{};
  if (csr->getHighHalf(hnum))
    {
      auto csrh = getImplementedCsr(hnum);
      if (not csrh)
        return false;
      value = (value << 32) >> 32;

      uint64_t hv = csrh->read();
      hv <<= 32;
      value |= hv;
    }

  return true;
}


template <typename URV>
uint64_t
CsRegs<URV>::read64(CsrNumber num) const
{
  uint64_t value = 0;

  auto csr = getImplementedCsr(num);
  if (csr)
    {
      value = csr->read();
      if (rv32_)
        {
          value = (value << 32) >> 32;
          CsrNumber hnum{};
          if (csr->getHighHalf(hnum))
            {
              auto csrh = getImplementedCsr(hnum);
              if (csrh)
                {
                  uint64_t hv = csrh->read();
                  hv <<= 32;
                  value |= hv;
                }
            }
        }
    }

  return value;
}


template <typename URV>
bool
CsRegs<URV>::isImsicSelectStrict(CsrNumber iselect, URV sel) const
{
  if (((sel << 1) >> 1) != sel)
    return false;   // Most sig bit set: custom extension, not IMSIC.

#if 0
  if (not isImsicSelect(sel))
    return false;  // Not in the IMSIC full range.
#endif

  if (aclic_ and isAclicSelect(sel))
    return false;  // In the ACLIC subset of IMSIC.

  // CTR and Smcdeleg allocate their ranges in SISELECT/VSISELECT only.
  if (iselect == CsrNumber::MISELECT)
    return true;

  if (isCtrSelect(sel))
    return false;  // CTR entry range (Smctr/Ssctr), not IMSIC.

  if (smcdelegOn_ and menvcfgCde() and isSmcdelegSelect(sel))
    return false;  // In the Smcdeleg subset of IMSIC.

  return true;   // In IMSIC proper.
}


template <typename URV>
void
CsRegs<URV>::updateGuestInterruptMasks()
{
  using CN = CsrNumber;

  // Only bits GEILEN:1 of HGEIE and HGEIP are implemented.
  unsigned xlen = sizeof(URV) * 8;
  unsigned geilen = geilen_ < xlen ? geilen_ : xlen - 1;
  URV mask = geilen ? (~URV(0) >> (xlen - 1 - geilen)) & ~URV(1) : 0;

  auto& hgeie = regs_.at(size_t(CN::HGEIE));
  hgeie.setWriteMask(mask);
  hgeie.setPokeMask(mask);

  auto& hgeip = regs_.at(size_t(CN::HGEIP));
  hgeip.setWriteMask(0);
  hgeip.setPokeMask(mask);
}


template <typename URV>
void
CsRegs<URV>::setDefaultMasks(const Isa& isa)
{
  using RVE = RvExtension;
  using CN = CsrNumber;
  using IC = InterruptCause;

  std::vector<URV> priorPokeMasks;
  priorPokeMasks.reserve(regs_.size());
  for (const auto& csr : regs_)
    priorPokeMasks.push_back(csr.getPokeMask());

  // Make VTYPE.ALTFMT writable if extension zvfbfa, zvfofp8min, zvfwbdota16bf, zvfqwbdota8f,
  // zvqwbdota8i, zvqwbdota16i, zvfqwdota8f, zvti8i32mm, zvtofp8fmm, or zvtbf16fmm.
  bool altFmt = (isa.isEnabled(RVE::Zvfbfa) or isa.isEnabled(RVE::Zvfofp8min) or
                 isa.isEnabled(RVE::Zvfwbdota16bf) or isa.isEnabled(RVE::Zvfqwbdota8f) or
                 isa.isEnabled(RVE::Zvqwbdota8i) or isa.isEnabled(RVE::Zvqwbdota16i) or
                 isa.isEnabled(RVE::Zvfqwdota8f) or isa.isEnabled(RVE::Zvti8i32mm) or
                 isa.isEnabled(RVE::Zvtofp8fmm) or isa.isEnabled(RVE::Zvtbf16fmm));

  auto csr = findCsr(CN::VTYPE);
  URV pm = csr->getPokeMask();
  VtypeFields<URV> fields(pm);
  fields.bits_.ALTFMT = altFmt;
  csr->setPokeMask(fields.value_);
  csr->setWriteMask(fields.value_);

  // Make MIP/MIE bits corresponding to the S and H extensions read only zero if
  // those extensions are not enabled.
  URV rozBits = 0;
  if (not isa.isEnabled(RVE::S))
    rozBits |= 0x222;  // SEIP/STIP/SSIP

  if (not isa.isEnabled(RVE::H))
    rozBits |= 0x1444;  // SGEIP/VSEIP/VSTIP/VSSIP

  if (not isa.isEnabled(RVE::Sscofpmf))
    rozBits |= 0x2000;  // LCOFIP

  for (CN cn : { CN::MIP , CN::MIE } )
    {
      auto csr = findCsr(cn);
      csr->setWriteMask(csr->getWriteMask() & ~rozBits);
      csr->setPokeMask(csr->getPokeMask() & ~rozBits);
    }

  // MHPMEVENT.SINH/UINH/VSINH/VUINH (MHPMEVENTH in RV32) are read-only zero for privilege
  // modes that are not implemented (Sscofpmf).
  if (isa.isEnabled(RVE::Sscofpmf))
    {
      bool s = isa.isEnabled(RVE::S), u = isa.isEnabled(RVE::U), h = isa.isEnabled(RVE::H);
      MhpmeventFields inh{0};
      inh.bits_.SINH = not s;
      inh.bits_.UINH = not u;
      inh.bits_.VSINH = not (h and s);
      inh.bits_.VUINH = not (h and u);
      URV roz = rv32_ ? URV(inh.value_ >> 32) : URV(inh.value_);
      for (unsigned i = 0; i < 29; ++i)
        {
          auto& csr = regs_.at(size_t(advance(rv32_ ? CN::MHPMEVENT3H : CN::MHPMEVENT3, i)));
          csr.setWriteMask(csr.getWriteMask() & ~roz);
          csr.setPokeMask(csr.getPokeMask() & ~roz);
        }
    }

  bool super = isa.isEnabled(RVE::S);
  bool user = isa.isEnabled(RVE::U);

  // MSTATUS fields of S-mode, U-mode, and the vector extension are read-only zero if
  // those are not implemented (machine.adoc §mstatus).
  {
    MstatusFields<URV> roz{0};
    if (not super)
      {
        roz.bits_.SIE = roz.bits_.SPIE = roz.bits_.SPP = 1;
        roz.bits_.SUM = roz.bits_.MXR = roz.bits_.TVM = roz.bits_.TSR = 1;
      }
    if (not user)
      roz.bits_.MPRV = 1;
    if (not super and not user)
      roz.bits_.TW = 1;
    // VS exists if V or any of its Zve sub-extensions is present.
    bool vec = false;
    for (auto ext : { RVE::V, RVE::Zve32x, RVE::Zve32f, RVE::Zve64x, RVE::Zve64f, RVE::Zve64d })
      vec = vec or isa.isEnabled(ext);
    if (not super and not vec)
      roz.bits_.VS = 3;
    auto& mstatus = regs_.at(size_t(CN::MSTATUS));
    mstatus.setWriteMask(mstatus.getWriteMask() & ~roz.value_);
    mstatus.setPokeMask(mstatus.getPokeMask() & ~roz.value_);
  }

  // SBE (bit 4 of MSTATUSH in RV32) is read-only zero
  if (rv32_)
    {
      auto& msh = regs_.at(size_t(CN::MSTATUSH));
      URV sbe = URV(1) << 4;
      URV mask = msh.getPokeMask();
      msh.setPokeMask(super? (mask | sbe) : (mask & ~sbe));
    }
    
  // Bits SEIP/STIP/SSIP are read-only-zero in CSRs MIP/MIE.
  URV sbits = ( URV(1) << unsigned(IC::S_EXTERNAL) |
                URV(1) << unsigned(IC::S_TIMER)    |
                URV(1) << unsigned(IC::S_SOFTWARE) );

  for (auto csrn : { CN::MIP, CN::MIE } )
    {
      auto csr = findCsr(csrn);
      URV mask = csr->getPokeMask();
      csr->setPokeMask(super? (mask | sbits) : (mask & ~sbits));
    }

  bool mdbltrp = isa.isEnabled(RVE::Smdbltrp);
  bool sdbltrp = isa.isEnabled(RVE::Ssdbltrp);
  bool zicfilp = isa.isEnabled(RVE::Zicfilp);
  bool zvtbase = isa.isEnabled(RVE::Zvtbase);

  // MSTATUS.MPV/GVA pokeable or read-only-zero depending on H extension.
  // MSTATUS.MDT pokeable or read-only-zero depending on Smdbltrp extension.
  // MSTATUS.MPELP pokeable or read-only-zero depending on Zicfilp
  if constexpr (sizeof(URV) == 4) // rv32
    {
      URV hyperBits = 0x3 << 6;
      auto& mstatush = regs_.at(size_t(CN::MSTATUSH));
      URV mask = mstatush.getPokeMask();
      mask = isa.isEnabled(RVE::H) ? (mask | hyperBits) : (mask & ~hyperBits);
      mstatush.setPokeMask(mask);

      URV mdtBit = URV(1) << 10;
      mask = mstatush.getPokeMask();
      mask = mdbltrp ? (mask | mdtBit) : (mask & ~mdtBit);
      mstatush.setPokeMask(mask);

      URV mpelp = URV(1) << 9;
      mask = mstatush.getPokeMask();
      mask = zicfilp ? (mask | mpelp) : (mask & ~mpelp);
      mstatush.setPokeMask(mask);
    }
  else
    {
      URV hyperBits = uint64_t(0x3) << 38;
      auto& mstatus = regs_.at(size_t(CN::MSTATUS));
      URV mask = mstatus.getPokeMask();
      mask = isa.isEnabled(RVE::H) ? (mask | hyperBits) : (mask & ~hyperBits);
      mstatus.setPokeMask(mask);

      URV mdtBit = URV(1) << 42;
      mask = mstatus.getPokeMask();
      mask = mdbltrp ? (mask | mdtBit) : (mask & ~mdtBit);
      mstatus.setPokeMask(mask);

      URV mpelp = URV(1) << 41;
      mask = mstatus.getPokeMask();
      mask = zicfilp ? (mask | mpelp) : (mask & ~mpelp);
      mstatus.setPokeMask(mask);

      // MSTATUS.SXL/UXL are read-only zero if S/U is not implemented.
      MstatusFields<URV> mf{mstatus.getResetValue()};
      if (not isa.isEnabled(RVE::S))
        mf.bits_.SXL = 0;
      if (not isa.isEnabled(RVE::U))
        mf.bits_.UXL = 0;
      mstatus.setInitialValue(mf.value_);
    }

  // MSTATUS.SPELP pokeable or read-only-zero depending on Zicfilp and S extensions.
  {
    auto& mstatus = regs_.at(size_t(CN::MSTATUS));
    MstatusFields<URV> mf{mstatus.getPokeMask()};
    mf.bits_.SPELP = zicfilp and super;
    mstatus.setPokeMask(mf.value_);
  }

  // MSTATUS.SDT (bit 24 in both rv32 and rv64) pokeable or read-only-zero depending on
  // Ssdbltrp extension.
  {
    URV sdtBit = URV(1) << 24;
    auto& mstatus = regs_.at(size_t(CN::MSTATUS));
    URV mask = mstatus.getPokeMask();
    mask = sdbltrp ? (mask | sdtBit) : (mask & ~sdtBit);
    mstatus.setPokeMask(mask);
  }

  // MSTATUS.MS (bits 29 and 30) writable/pokeable or roz depending on Zvtbase. MS is
  // defined analogously to FS: it is writable by software.
  {
    URV msBits = URV(3) << 29;
    auto& mstatus = regs_.at(size_t(CN::MSTATUS));
    URV mask = mstatus.getPokeMask();
    mask = zvtbase ? (mask | msBits) : (mask & ~msBits);
    mstatus.setPokeMask(mask);
    mask = mstatus.getWriteMask();
    mask = zvtbase ? (mask | msBits) : (mask & ~msBits);
    mstatus.setWriteMask(mask);

    // VSSTATUS.MS gated by extensions Zvtbase and H.
    auto& vsstatus = regs_.at(size_t(CN::VSSTATUS));
    bool enabled = isa.isEnabled(RVE::H) and zvtbase;
    mask = vsstatus.getPokeMask();
    mask = enabled ? (mask | msBits) : (mask & ~msBits);
    vsstatus.setPokeMask(mask);
    mask = vsstatus.getWriteMask();
    mask = enabled ? (mask | msBits) : (mask & ~msBits);
    vsstatus.setWriteMask(mask);

    // SSTATUS.MS shadows MSTATUS.MS (zvt.adoc: "shadowed in sstatus[30:29]").
    auto& sstatusCsr = regs_.at(size_t(CN::SSTATUS));
    mask = sstatusCsr.getReadMask();
    mask = zvtbase ? (mask | msBits) : (mask & ~msBits);
    sstatusCsr.setReadMask(mask);
    mask = sstatusCsr.getWriteMask();
    mask = zvtbase ? (mask | msBits) : (mask & ~msBits);
    sstatusCsr.setWriteMask(mask);
    mask = sstatusCsr.getPokeMask();
    mask = zvtbase ? (mask | msBits) : (mask & ~msBits);
    sstatusCsr.setPokeMask(mask);

    // MTYPE CSR implemented if Zvtbase.
    if (auto mtype = findCsr(CN::MTYPE))
      mtype->setImplemented(zvtbase);
  }

  // MENVCFG/HENVCFG.DTE pokeable or read-only-zero deppending  on Ssdbltrp
  if constexpr (sizeof(URV) == 8)
    {
      auto dteBit = URV(1) << 59;  // full 64-bit position
      for (auto csrn : { CN::MENVCFG, CN::HENVCFG } )
        {
          auto& cfg = regs_.at(size_t(csrn));
          URV mask = cfg.getPokeMask();
          mask = sdbltrp ? (mask | dteBit) : (mask & ~dteBit);
          cfg.setPokeMask(mask);
        }
    }
  else
    {
      auto dteBit = URV(1) << 27;  // high-word position in RV32
      for (auto csrn : { CN::MENVCFGH, CN::HENVCFGH } )
        {
          auto& cfg = regs_.at(size_t(csrn));
          URV mask = cfg.getPokeMask();
          mask = sdbltrp ? (mask | dteBit) : (mask & ~dteBit);
          cfg.setPokeMask(mask);
        }
    }

  // MENVCFG/HENVCFG.CDE pokeable or read-only-zero deppending  on smcdeleg
  bool smcdeleg = isa.isEnabled(RVE::Smcdeleg) and isa.isEnabled(RVE::Sscsrind);
  if constexpr (sizeof(URV) == 8)
    {
      auto cdeBit = URV(1) << 60;
      auto& menvcfg = regs_.at(size_t(CN::MENVCFG));
      URV mask = menvcfg.getPokeMask();
      mask = smcdeleg ? (mask | cdeBit) : (mask & ~cdeBit);
      menvcfg.setPokeMask(mask);
    }
  else
    {
      auto cdeBit = URV(1) << 28;
      auto& menvcfg = regs_.at(size_t(CN::MENVCFGH));
      URV mask = menvcfg.getPokeMask();
      mask = smcdeleg ? (mask | cdeBit) : (mask & ~cdeBit);
      menvcfg.setPokeMask(mask);
    }

  // MENVCFG/SENVCFG/HENVCFG.CBIE/CBCFE read-only-zero without Zicbom, CBZE read-only-zero
  // without Zicboz.
  URV cboBits = 0;
  if (not isa.isEnabled(RVE::Zicbom))
    cboBits |= 0x70;  // CBIE (bits 5:4) and CBCFE (bit 6).
  if (not isa.isEnabled(RVE::Zicboz))
    cboBits |= 0x80;  // CBZE (bit 7).
  for (auto csrn : { CN::MENVCFG, CN::SENVCFG, CN::HENVCFG } )
    {
      auto& cfg = regs_.at(size_t(csrn));
      cfg.setPokeMask(cfg.getPokeMask() & ~cboBits);
    }

  // MNSTATUS.MNPV read-only-zero without H, MNSTATUS.MNPELP read-only-zero without Zicfilp.
  {
    MnstatusFields mnf{0};
    mnf.bits_.MNPV = not isa.isEnabled(RVE::H);
    mnf.bits_.MNPELP = not zicfilp;
    auto& mnstatus = regs_.at(size_t(CN::MNSTATUS));
    mnstatus.setPokeMask(mnstatus.getPokeMask() & ~URV(mnf.value_));
  }

  // SSTATUS.SDT
  auto& sstatus = regs_.at(size_t(CN::SSTATUS));
  URV sdtBit = URV(1) << 24;
  URV mask = sstatus.getPokeMask();
  mask = super ? (mask | URV(sdtBit)) : (mask & ~URV(sdtBit));
  sstatus.setPokeMask(mask);

  // LCOF in MIE/MIP/SIE/SIP depends on the Sscofpmf extension.
  auto lcofBit = URV(1) << URV(InterruptCause::LCOF);
  bool sscof = isa.isEnabled(RVE::Sscofpmf);
  for (auto csrn : {CN::MIE, CN::MIP, CN::SIE, CN::SIP})
    {
      auto csr = findCsr(csrn);
      if (sscof)
        csr->setPokeMask(csr->getPokeMask() | lcofBit);
      else
        csr->setPokeMask(csr->getPokeMask() & ~lcofBit);
    }

  // HSTATUS.HUPMM depends on the Ssnmp extension. Same for PMM field in SENVCFG/HENVCFG.
  if (not rv32_)
    {
      uint8_t mask = isa.isEnabled(RVE::Ssnpm)? 0x3 : 0;
      SenvcfgFields<uint64_t> sf{regs_.at(size_t(CN::SENVCFG)).getPokeMask()};
      sf.bits_.PMM = mask;
      regs_.at(size_t(CN::SENVCFG)).setPokeMask(sf.value_);

      HenvcfgFields<uint64_t> hf{regs_.at(size_t(CN::HENVCFG)).getPokeMask()};
      hf.bits_.PMM = mask;
      regs_.at(size_t(CN::HENVCFG)).setPokeMask(hf.value_);

      auto& hstatus = regs_.at(size_t(CN::HSTATUS));

      HstatusFields<uint64_t> hsf{hstatus.getPokeMask()};
      hsf.bits_.HUPMM = mask;
      hstatus.setPokeMask(hsf.value_);
    }

  // Configure guest interrupts in HGEIE and HGEIP
  updateGuestInterruptMasks();

  auto& mstatus = regs_.at(size_t(CN::MSTATUS));
  bool mSpelp = MstatusFields<URV>(mstatus.getPokeMask()).bits_.SPELP;

  // SSTATUS.SPELP pokeable if Zicfilp and S extensions and if pokeable in MSTATUS.
  MstatusFields<URV> sfields{sstatus.getPokeMask()};  // MstatusFields works for Sstatus
  sfields.bits_.SPELP = super and zicfilp and mSpelp;
  sstatus.setPokeMask(sfields.value_);

  auto& vsstatus = regs_.at(size_t(CN::VSSTATUS));
  MstatusFields<URV> vsf{vsstatus.getPokeMask()};
  vsf.bits_.SPELP = isa.isEnabled(RVE::H) and zicfilp;
  vsf.bits_.SDT = isa.isEnabled(RVE::H) and sdbltrp;  // VSSTATUS.SDT pokeable with Ssdbltrp.
  vsstatus.setPokeMask(vsf.value_);

  // DCSR.PELP exists (pokeable, so that a halt can save ELP in it) only with Zicfilp.
  auto& dcsr = regs_.at(size_t(CN::DCSR));
  DcsrFields<URV> dcf{dcsr.getPokeMask()};
  dcf.bits_.PELP = zicfilp;
  dcsr.setPokeMask(dcf.value_);

  // Bit 1 of MTVEC is pokeable and writable if SMIJT is enabled: interrupt jump table
  // mode is MTVEC.MODE = 11.
  if (isa.isEnabled(RVE::Smijt))
    {
      auto& mtvec = regs_.at(size_t(CN::MTVEC));
      mtvec.setPokeMask(mtvec.getPokeMask() | 0x2);
      mtvec.setWriteMask(mtvec.getWriteMask() | 0x2);
    }

  // Bit 1 of STVEC is pokeable and writable if SSIJT is enabled: interrupt jump table
  // mode is STVEC.MODE = 11.
  if (isa.isEnabled(RVE::Ssijt))
    {
      auto& stvec = regs_.at(size_t(CN::STVEC));
      stvec.setPokeMask(stvec.getPokeMask() | 0x2);
      stvec.setWriteMask(stvec.getWriteMask() | 0x2);
    }

  // Bits made read-only above are also removed from the write mask so that the reported
  // write mask (e.g. to a co-simulation bridge) matches the effective write behavior.
  for (size_t ix = 0; ix < regs_.size(); ++ix)
    {
      auto& csr = regs_.at(ix);
      URV cleared = priorPokeMasks.at(ix) & ~csr.getPokeMask();
      if (cleared)
        csr.setWriteMask(csr.getWriteMask() & ~cleared);
    }

  // Bit 63 (SE) of mstateen1-3 may be read-only zero only if the hypervisor extension is
  // not implemented; otherwise, it must be writeable.
  URV se = URV(1) << (8*sizeof(URV) - 1);  // Bit 63 (bit 31 of high CSR in rv32).
  auto updateSe = [this, se] (CN csrn) {
    auto csr = findCsr(csrn);
    if (csr)
      {
        csr->setPokeMask(csr->getPokeMask() | se);
        csr->setWriteMask(csr->getWriteMask() | se);
      }
  };

  bool hasHyper = isa.isEnabled(RVE::H);
  for (unsigned ix = 1; ix <= 3; ++ix)
    {
      if (hasHyper)
        updateSe(advance(rv32_ ? CN::MSTATEEN0H : CN::MSTATEEN0, ix));
      updateSe(advance(rv32_ ? CN::HSTATEEN0H : CN::HSTATEEN0, ix));
    }
}


template <typename URV>
bool
CsRegs<URV>::peekIndirectCsr(CsrNumber csrn, URV index, URV& value) const
{
  using enum CsrNumber;

  PrivilegeMode pm = PrivilegeMode::Machine;
  bool virtMode = false;

  switch (csrn)
    {
    case MIREG : return readMireg (index, value, virtMode);
    case MIREG2: return readMireg2(index, value, virtMode);
    case MIREG3: return readMireg3(index, value, virtMode);
    case MIREG4: return readMireg4(index, value, virtMode);
    case MIREG5: return readMireg5(index, value, virtMode);
    case MIREG6: return readMireg6(index, value, virtMode);

    case SIREG : return readSireg (index, value, pm, virtMode);
    case SIREG2: return readSireg2(index, value, pm, virtMode);
    case SIREG3: return readSireg3(index, value, pm, virtMode);
    case SIREG4: return readSireg4(index, value, pm, virtMode);
    case SIREG5: return readSireg5(index, value, pm, virtMode);
    case SIREG6: return readSireg6(index, value, pm, virtMode);

    case VSIREG : return readVsireg (index, value, pm, virtMode);
    case VSIREG2: return readVsireg2(index, value, pm, virtMode);
    case VSIREG3: return readVsireg3(index, value, pm, virtMode);
    case VSIREG4: return readVsireg4(index, value, pm, virtMode);
    case VSIREG5: return readVsireg5(index, value, pm, virtMode);
    case VSIREG6: return readVsireg6(index, value, pm, virtMode);

    default: break;
    }

  return false;
}


template class WdRiscv::CsRegs<uint32_t>;
template class WdRiscv::CsRegs<uint64_t>;
