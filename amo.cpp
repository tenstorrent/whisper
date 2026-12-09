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

#include <climits>
#include <mutex>
#include <atomic>
#include <cassert>

#include "instforms.hpp"
#include "DecodedInst.hpp"
#include "Hart.hpp"
#include "Mcm.hpp"
#include "PerfApi.hpp"

using namespace WdRiscv;


template <typename URV>
ExceptionCause
Hart<URV>::validateAmoAddr(uint64_t& addr, uint64_t& gaddr, uint64_t& faultAddr,
                           unsigned accessSize)
{
  using EC = ExceptionCause;

  URV mask = URV(accessSize) - 1;
  bool misal = (addr & mask) != 0;

  // Only an address-misaligned exception may take priority over page faults and access
  // faults. An access fault for a misaligned AMO that could otherwise complete is not
  // ranked above them, and an AMO within a misaligned atomicity granule raises no
  // alignment exception, so these need the address translated and checked first.
  if (misal and misalHasPriority_ and not misalAtomicCauseAccessFault_)
    return EC::STORE_ADDR_MISAL;

  uint64_t addr2 = addr;
  uint64_t gaddr2 = gaddr;
  bool hyper = false, amo = true, isSc = false;

  auto cause = determineStoreException(addr, addr2, gaddr, gaddr2, accessSize, hyper,
                                       amo, isSc);

  if (cause != ExceptionCause::NONE)
    {
      // An access fault resulting from a misaligned access reports the effective address
      // (already in faultAddr). Otherwise report the part of the access that faulted.
      if (cause == EC::STORE_ADDR_MISAL and misalAtomicCauseAccessFault_)
        cause = EC::STORE_ACC_FAULT;
      else
        faultAddr = ldStFaultAddr_;
      return cause;
    }

  if (injectException_ != EC::NONE and injectExceptionIsLd_)
    return injectException_;

  return ExceptionCause::NONE;
}


template <typename URV>
template <typename LOAD_TYPE>   // Interger type: int8_t, int16_t int32_t, or int64_t
bool
Hart<URV>::amoLoad([[maybe_unused]] const DecodedInst* di, uint64_t virtAddr,
                   [[maybe_unused]] Pma::Attrib  attrib, uint64_t& pa,
                   uint64_t& gpa, uint64_t& value)
{
  //assert(sizeof(LOAD_TYPE) <= sizeof(URV));

  ldStAddr_ = virtAddr;   // For reporting load addr in trace-mode.
  ldStFaultAddr_ = virtAddr;
  ldStPhysAddr1_ = ldStAddr_;
  ldStPhysAddr2_ = ldStAddr_;
  ldStSize_ = sizeof(LOAD_TYPE);
  ldStAtomic_ = true;
  ldStWrite_ = false;

#ifndef FAST_SLOPPY

  if (hasActiveTrigger())
    {
      uint64_t pmva = applyPointerMask(virtAddr, true /*isLoad*/);
      ldStAddrTriggerHit(pmva, ldStSize_, TriggerTiming::Before, true /*isLoad*/,
                         true /*isStore*/);
    }

  if (breakpOrEnterDebugTripped())
    return false;

  pa = gpa = virtAddr;
  uint64_t faultAddr = applyPointerMask(virtAddr, false);
  auto cause = validateAmoAddr(pa, gpa, faultAddr, ldStSize_);
  ldStPhysAddr1_ = pa;
  ldStPhysAddr2_ = pa;

  if (cause == ExceptionCause::NONE)
    {
      // IMSIC and APLIC support only naturally aligned 32-bit simple reads and writes (AIA
      // spec): an AMO to them is reported as an access fault and must not be performed.
      if (isImsicAddr(pa) or isAplicAddr(pa))
	cause = ExceptionCause::STORE_ACC_FAULT;
      else
        {
          Pma pma = pmaMgr_.accessPma(pa);
          // Check for non-cacheable pbmt
          pma = overridePmaWithPbmt(pma, virtMem_.lastEffectivePbmt());
          if (not pma.hasAttrib(attrib))
            cause = ExceptionCause::STORE_ACC_FAULT;
        }
    }

  if (cause != ExceptionCause::NONE)
    {
      initiateStoreException(di, cause, faultAddr, gpa);
      return false;
    }

#endif

  using ULT = std::make_unsigned_t<LOAD_TYPE>;  // Unsigned load type
  ULT uval = 0;

  bool hasOooVal = false;
  if (ooo_)   // Out of order execution (mcm or perfApi)
    {
      uint64_t oooVal = 0;
      bool isVec = false;
      hasOooVal = getOooLoadValue(virtAddr, pa, pa, ldStSize_, isVec, oooVal);
      if (hasOooVal)
	uval = oooVal;
    }

  if (not hasOooVal)
    memRead(pa, pa, uval);

  value = int64_t(LOAD_TYPE(uval)); // Sign extend.
  return true;  // Success.
}


template <typename URV>
template <typename LOAD_TYPE>
bool
Hart<URV>::loadReserve(const DecodedInst* di, uint32_t rd, uint32_t rs1)
{
  URV virtAddr = intRegs_.read(rs1);

  ldStAddr_ = virtAddr;   // For reporting load addr in trace-mode.
  ldStFaultAddr_ = virtAddr;
  ldStPhysAddr1_ = ldStAddr_;
  ldStPhysAddr2_ = ldStAddr_;
  ldStSize_ = sizeof(LOAD_TYPE);
  ldStAtomic_ = true;

  if (hasActiveTrigger())
    {
      bool isLd = true;
      uint64_t pmva = applyPointerMask(virtAddr, isLd);
      ldStAddrTriggerHit(pmva, ldStSize_, TriggerTiming::Before, isLd);
    }

  if (breakpOrEnterDebugTripped())
    return false;

  // Unsigned version of LOAD_TYPE
  using ULT = std::make_unsigned_t<LOAD_TYPE>;

  uint64_t addr1 = virtAddr, addr2 = virtAddr;
  uint64_t gaddr1 = virtAddr;
  auto cause = ExceptionCause::NONE;
  uint64_t faultAddr = applyPointerMask(virtAddr, true);

#ifndef FAST_SLOPPY
  uint64_t gaddr2 = virtAddr;

  using enum RvExtension;
  auto ext = di->extension();
  bool amo = di->isAmo() or ext == Zalasr;
  bool isLr = di->isLr();
  bool hyper = false;
  cause = determineLoadException(addr1, addr2, gaddr1, gaddr2, ldStSize_, hyper, amo, isLr);
  if (cause != ExceptionCause::NONE)
    faultAddr = ldStFaultAddr_;  // Part of the access that faulted.
#endif

  // An access fault resulting from a misaligned access reports the effective address.
  if (cause == ExceptionCause::LOAD_ADDR_MISAL and misalAtomicCauseAccessFault_)
    {
      cause = ExceptionCause::LOAD_ACC_FAULT;
      faultAddr = applyPointerMask(virtAddr, true);
    }

  ldStPhysAddr1_ = addr1;
  ldStPhysAddr2_ = addr2;

  bool fail = false;

  // LR must be naturally aligned. A misaligned load-acquire is allowed within a misaligned
  // atomicity granule (checked by determineLoadException).
  if ((addr1 & (ldStSize_ - 1)) != 0 and di->extension() != RvExtension::Zalasr)
    fail = true;

  if (cause == ExceptionCause::NONE)
    {
      Pma pma = pmaMgr_.accessPma(addr1);
      pma = overridePmaWithPbmt(pma, virtMem_.lastEffectivePbmt());
      if (di->extension() != RvExtension::Zalasr)
        fail = fail or not pma.isRsrv();
    }

  if (fail and cause == ExceptionCause::NONE)
    cause = ExceptionCause::LOAD_ACC_FAULT;

  if (cause != ExceptionCause::NONE)
    {
      initiateLoadException(di, cause, faultAddr, gaddr1);
      return false;
    }

  ULT uval = 0;

  bool hasOooVal = false;
  if (ooo_)
    {
      uint64_t oooVal = 0;
      bool isVec = false;
      hasOooVal = getOooLoadValue(virtAddr, addr1, addr1, ldStSize_, isVec, oooVal);
      if (hasOooVal)
	uval = oooVal;
    }

  if (not hasOooVal)
    memRead(addr1, addr1, uval);

  if (traceCacheOn_)
    traceCache(virtAddr, addr1, addr1, true, false, false, false, false);

  URV value = uval;
  if (not std::is_same<ULT, LOAD_TYPE>::value)
    value = SRV(LOAD_TYPE(uval)); // Sign extend.

  // Check for load-data-trigger.
  if (hasActiveTrigger())
    {
      TriggerTiming timing = TriggerTiming::Before;
      bool isLoad = true;
      ldStDataTriggerHit(uval, sizeof(uval), timing, isLoad);
      if (breakpOrEnterDebugTripped())
        return false;
    }

  intRegs_.write(rd, value);
  return true;
}


template <typename URV>
void
Hart<URV>::execLr_w(const DecodedInst* di)
{
  if (not isRva() and not isRvZalrsc())
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  lrCount_++;
  if (not loadReserve<int32_t>(di, di->op0(), di->op1()))
    return;

  unsigned size = 4;
  uint64_t resAddr = ldStPhysAddr1_;
  if (lrResSize_ > size)
    {
      // Snap reservation address to the closest smaller muliple of
      // the reservation size (assumed to be a power of 2).
      size = lrResSize_;
      resAddr &= ~uint64_t(size - 1);
    }

  makeLr(resAddr, size);
  lrSuccess_++;
}


// Common code for store conditional (e.g. sc.w) and store release (e.g. sw.rl).
// STORE_TYPE is an unsigned integer of size 1, 2, 4, or 8 bytes. Sizes 8 and 4 are for
// store conditional. Remaining sizes are for store-release.
template <typename URV>
template <typename STORE_TYPE>
bool
Hart<URV>::storeCondRel(const DecodedInst* di, URV virtAddr, STORE_TYPE storeVal)
{
  ldStAtomic_ = true;

  ldStAddr_ = virtAddr;   // For reporting ld/st addr in trace-mode.
  ldStFaultAddr_ = virtAddr;
  ldStPhysAddr1_ = ldStPhysAddr2_ = ldStAddr_;
  ldStSize_ = sizeof(STORE_TYPE);

  bool isLd = false;  // Not a load.
  uint64_t pmva = applyPointerMask(virtAddr, isLd);

  // ld/st-address or instruction-address triggers have priority over
  // ld/st access or misaligned exceptions.
  bool hasTrig = hasActiveTrigger();
  TriggerTiming timing = TriggerTiming::Before;
  if (hasTrig)
    {
      ldStAddrTriggerHit(pmva, ldStSize_, timing, isLd);
      ldStDataTriggerHit(storeVal, sizeof(storeVal), timing, isLd);
    }

  if (breakpOrEnterDebugTripped())
    return false;

  // Misaligned store causes an exception.
  constexpr unsigned alignMask = sizeof(STORE_TYPE) - 1;
  bool misal = virtAddr & alignMask;
  misalignedLdSt_ = misal;

  using EC = ExceptionCause;
  bool isStRel = di->extension() == RvExtension::Zalasr;

  // SC must be naturally aligned. A misaligned store-release is allowed within a misaligned
  // atomicity granule (checked by determineStoreException). Only an address-misaligned
  // exception may take priority over page faults and access faults: when misaligned SC
  // reports an access fault, the address is translated and checked first.
  if (misal and misalHasPriority_ and not misalAtomicCauseAccessFault_ and not isStRel)
    {
      initiateStoreException(di, EC::STORE_ADDR_MISAL, pmva, virtAddr);
      return false;
    }

  uint64_t addr1 = virtAddr, addr2 = virtAddr;
  uint64_t gaddr1 = virtAddr, gaddr2 = virtAddr;
  bool hyper = false;
  bool amo = di->extension() == RvExtension::Zalasr;
  auto cause = determineStoreException(addr1, addr2, gaddr1, gaddr2, ldStSize_, hyper,
                                       amo, di->isSc());
  uint64_t faultAddr = cause == EC::NONE ? pmva : ldStFaultAddr_;  // Part that faulted.

  if (cause == EC::STORE_ADDR_MISAL and misalAtomicCauseAccessFault_)
    {
      // An access fault resulting from a misaligned access reports the effective address.
      cause = EC::STORE_ACC_FAULT;
      faultAddr = pmva;
    }

  // Store conditionals may also take exception
  if (injectException_ != EC::NONE and injectExceptionIsLd_)
    cause = injectException_;

  ldStPhysAddr1_ = addr1;
  ldStPhysAddr2_ = addr2;

  Pma pma = pmaMgr_.accessPma(addr1);
  pma = overridePmaWithPbmt(pma, virtMem_.lastEffectivePbmt());

  // Currently no additional PMA requirements for for store-release.
  if (cause == EC::NONE and not isStRel)
    {
      if (not pma.isRsrv())
        cause = EC::STORE_ACC_FAULT;
    }

  if (breakpOrEnterDebugTripped())
    return false;

  if (cause == EC::NONE and misal and not isStRel)
    cause = misalAtomicCauseAccessFault_ ? EC::STORE_ACC_FAULT : EC::STORE_ADDR_MISAL;

  // Special case for injected exception on non-load instruction.
  if (cause != EC::NONE and injectException_ != EC::NONE and injectExceptionIsLd_)
    cause = injectException_;

  if (cause != EC::NONE)
    {
      initiateStoreException(di, cause, faultAddr, gaddr1);
      return false;
    }

  if (not isStRel)    // If store-conditional
    {
      bool lrOk = hasLr(addr1, ldStSize_);

      // In MCM mode, the SC is ordered in memory at the time of its merge-buffer bypass:
      // writes by other harts that are ordered after the bypass must not cancel the
      // reservation even though Whisper executes the SC later, at retire. So the hart must
      // have had the reservation at the time of the bypass. Without a bypass, a
      // non-cacheable SC has no reservation (the RTL failed it). A cacheable SC without a
      // bypass is judged by the current reservation: the RTL failed it and Whisper will
      // report a mismatch if the reservation is still there.
      if (mcm_ and (not pma.isCacheable() or mcm_->hasBypass(*this, execCount_)))
        lrOk = mcm_->hasBypassLr(*this, execCount_, addr1, ldStSize_);

      if (not lrOk)
        return false;   // Store conditional must have a reservation.
    }

  ldStData_ = storeVal;
  ldStWrite_ = true;

  if (ooo_)
    {
      if (perfApi_)
	perfApi_->setStoreData(hartIx_, execCount_, addr1, addr2, ldStSize_, storeVal);
      return true;  // Memory updated when merge-buffer written or when sc is retired.
    }

  if (isStRel)
    memory_.invalidateOtherHartLr(hartIx_, addr1, ldStSize_);

  memWrite(addr1, addr1, storeVal);

  STORE_TYPE temp = 0;
  memPeek(addr1, addr2, temp);
  ldStData_ = temp;

  if (traceCacheOn_)
    traceCache(virtAddr, addr1, addr1, false, true, false, false, false);

  invalidateDecodeCache(addr1, sizeof(STORE_TYPE));
  return true;
}


template <typename URV>
void
Hart<URV>::execSc_w(const DecodedInst* di)
{
  if (not isRva() and not isRvZalrsc())
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  scPassed_ = false;   // For performance counters.

  uint32_t rd = di->op0(), rs1 = di->op1();
  URV value = intRegs_.read(di->op2());
  URV addr = intRegs_.read(rs1);
  scCount_++;

  bool ok = storeCondRel(di, addr, uint32_t(value));

  // If there is an exception then reservation may/may-not be dropped
  // depending on config.
  if (not keepReservOnScException_ or not hasException_)
    if (not perfApi_)
      cancelLr(CancelLrCause::SC); // Clear LR reservation (if any).

  if (ok)
    {
      memory_.invalidateOtherHartLr(hartIx_, ldStPhysAddr1_, 4);
      intRegs_.write(rd, 0); // success
      scSuccess_++;
      scPassed_ = true;
      return;
    }

  // If exception or trigger tripped then rd is not modified.
  if (breakpOrEnterDebugTripped() or hasException_)
    return;

  intRegs_.write(di->op0(), 1);  // fail
}


template <typename URV>
template <typename OP>
void
Hart<URV>::execAmo32Op(const DecodedInst* di, Pma::Attrib attrib, OP op)
{
  if (not isRva() and not isRvZaamo())
    {
      illegalInst(di);
      return;
    }

  // Lock mutex to serialize AMO instructions. Unlock automatically on
  // exit from this scope.
  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedValue = 0;
  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV virtAddr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int32_t>(di, virtAddr, attrib, pa, gpa, loadedValue);
  if (loadOk)
    {
      URV addr = intRegs_.read(rs1);

      URV rdVal = loadedValue;
      URV rs2Val = intRegs_.read(rs2);
      URV result = op(rs2Val, rdVal);

      bool storeOk = store<uint32_t>(di, addr, uint32_t(result), false);

      if (storeOk and not breakpOrEnterDebugTripped())
	{
	  intRegs_.write(rd, rdVal);
	  ldStData_ = uint32_t(result);
	  ldStWrite_ = true;
	}
    }
}


template <typename URV>
void
Hart<URV>::execAmoadd_w(const DecodedInst* di)
{
  execAmo32Op(di, Pma::AmoOther, std::plus<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoswap_w(const DecodedInst* di)
{
  auto getFirst = [] (URV a, URV) -> URV {
    return a;
  };

  execAmo32Op(di, Pma::AmoSwap, getFirst);
}


template <typename URV>
void
Hart<URV>::execAmoxor_w(const DecodedInst* di)
{
  execAmo32Op(di, Pma::AmoLogical, std::bit_xor{});
}


template <typename URV>
void
Hart<URV>::execAmoor_w(const DecodedInst* di)
{
  execAmo32Op(di, Pma::AmoLogical, std::bit_or{});
}


template <typename URV>
void
Hart<URV>::execAmoand_w(const DecodedInst* di)
{
  execAmo32Op(di, Pma::AmoLogical, std::bit_and{});
}


template <typename URV>
void
Hart<URV>::execAmomin_w(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    auto sa = static_cast<int32_t>(a);
    auto sb = static_cast<int32_t>(b);
    return std::min(sa, sb);
  };
  execAmo32Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmominu_w(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    auto ua = static_cast<uint32_t>(a);
    auto ub = static_cast<uint32_t>(b);
    return std::min(ua, ub);
  };
  execAmo32Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmomax_w(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    auto sa = static_cast<int32_t>(a);
    auto sb = static_cast<int32_t>(b);
    return std::max(sa, sb);
  };
  execAmo32Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmomaxu_w(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    auto ua = static_cast<uint32_t>(a);
    auto ub = static_cast<uint32_t>(b);
    return std::max(ua, ub);
  };
  execAmo32Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
template <typename OP>
void
Hart<URV>::execAmo8Op(const DecodedInst* di, Pma::Attrib attrib, OP op)
{
  if (not isRvZabha())
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedValue = 0;
  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV virtAddr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int8_t>(di, virtAddr, attrib, pa, gpa, loadedValue);
  if (loadOk)
    {
      URV addr = intRegs_.read(rs1);
      URV rdVal = loadedValue;
      URV rs2Val = intRegs_.read(rs2);
      URV result = op(rs2Val & 0xff, rdVal);

      bool storeOk = store<uint8_t>(di, addr, uint8_t(result), false);

      if (storeOk and not breakpOrEnterDebugTripped())
        {
          intRegs_.write(rd, SRV(int8_t(rdVal)));
          ldStData_ = uint8_t(result);
          ldStWrite_ = true;
        }
    }
}


template <typename URV>
template <typename OP>
void
Hart<URV>::execAmo16Op(const DecodedInst* di, Pma::Attrib attrib, OP op)
{
  if (not isRvZabha())
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedValue = 0;
  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV virtAddr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int16_t>(di, virtAddr, attrib, pa, gpa, loadedValue);
  if (loadOk)
    {
      URV addr = intRegs_.read(rs1);
      URV rdVal = loadedValue;
      URV rs2Val = intRegs_.read(rs2);
      URV result = op(rs2Val & 0xffff, rdVal);

      bool storeOk = store<uint16_t>(di, addr, uint16_t(result), false);

      if (storeOk and not breakpOrEnterDebugTripped())
        {
          intRegs_.write(rd, SRV(int16_t(rdVal)));
          ldStData_ = uint16_t(result);
          ldStWrite_ = true;
        }
    }
}


template <typename URV>
void
Hart<URV>::execAmoswap_b(const DecodedInst* di)
{
  auto getFirst = [] (URV a, URV) -> URV { return a; };
  execAmo8Op(di, Pma::AmoSwap, getFirst);
}


template <typename URV>
void
Hart<URV>::execAmoadd_b(const DecodedInst* di)
{
  execAmo8Op(di, Pma::AmoOther, std::plus<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoxor_b(const DecodedInst* di)
{
  execAmo8Op(di, Pma::AmoLogical, std::bit_xor<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoand_b(const DecodedInst* di)
{
  execAmo8Op(di, Pma::AmoLogical, std::bit_and<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoor_b(const DecodedInst* di)
{
  execAmo8Op(di, Pma::AmoLogical, std::bit_or<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmomin_b(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    return std::min(static_cast<int8_t>(a), static_cast<int8_t>(b));
  };
  execAmo8Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmomax_b(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    return std::max(static_cast<int8_t>(a), static_cast<int8_t>(b));
  };
  execAmo8Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmominu_b(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    return std::min(static_cast<uint8_t>(a), static_cast<uint8_t>(b));
  };
  execAmo8Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmomaxu_b(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    return std::max(static_cast<uint8_t>(a), static_cast<uint8_t>(b));
  };
  execAmo8Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmoswap_h(const DecodedInst* di)
{
  auto getFirst = [] (URV a, URV) -> URV { return a; };
  execAmo16Op(di, Pma::AmoSwap, getFirst);
}


template <typename URV>
void
Hart<URV>::execAmoadd_h(const DecodedInst* di)
{
  execAmo16Op(di, Pma::AmoOther, std::plus<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoxor_h(const DecodedInst* di)
{
  execAmo16Op(di, Pma::AmoLogical, std::bit_xor<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoand_h(const DecodedInst* di)
{
  execAmo16Op(di, Pma::AmoLogical, std::bit_and<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoor_h(const DecodedInst* di)
{
  execAmo16Op(di, Pma::AmoLogical, std::bit_or<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmomin_h(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    return std::min(static_cast<int16_t>(a), static_cast<int16_t>(b));
  };
  execAmo16Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmomax_h(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    return std::max(static_cast<int16_t>(a), static_cast<int16_t>(b));
  };
  execAmo16Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmominu_h(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    return std::min(static_cast<uint16_t>(a), static_cast<uint16_t>(b));
  };
  execAmo16Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmomaxu_h(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    return std::max(static_cast<uint16_t>(a), static_cast<uint16_t>(b));
  };
  execAmo16Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmocas_b(const DecodedInst* di)
{
  if (not isRvZabha() or not isRvzacas())
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedValue = 0;
  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV virtAddr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int8_t>(di, virtAddr, Pma::AmoArith, pa, gpa, loadedValue);
  if (loadOk)
    {
      URV addr = intRegs_.read(rs1);
      URV expected = intRegs_.read(rd) & 0xff;
      URV rs2Val = intRegs_.read(rs2) & 0xff;

      if ((loadedValue & 0xff) == expected)
        {
          bool storeOk = store<uint8_t>(di, addr, uint8_t(rs2Val), false);
          if (storeOk and not breakpOrEnterDebugTripped())
            {
              intRegs_.write(rd, SRV(int8_t(loadedValue)));
              ldStData_ = loadedValue;
              ldStWrite_ = true;
            }
        }
      else
        intRegs_.write(rd, SRV(int8_t(loadedValue)));
    }
}


template <typename URV>
void
Hart<URV>::execAmocas_h(const DecodedInst* di)
{
  if (not isRvZabha() or not isRvzacas())
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedValue = 0;
  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV virtAddr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int16_t>(di, virtAddr, Pma::AmoArith, pa, gpa, loadedValue);
  if (loadOk)
    {
      URV addr = intRegs_.read(rs1);
      URV expected = intRegs_.read(rd) & 0xffff;
      URV rs2Val = intRegs_.read(rs2) & 0xffff;

      if ((loadedValue & 0xffff) == expected)
        {
          bool storeOk = store<uint16_t>(di, addr, uint16_t(rs2Val), false);
          if (storeOk and not breakpOrEnterDebugTripped())
            {
              intRegs_.write(rd, SRV(int16_t(loadedValue)));
              ldStData_ = loadedValue;
              ldStWrite_ = true;
            }
        }
      else
        intRegs_.write(rd, SRV(int16_t(loadedValue)));
    }
}


template <typename URV>
void
Hart<URV>::execLr_d(const DecodedInst* di)
{
  bool enabled = isRv64() and (isRva() or isRvZalrsc());
  if (not enabled)
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  lrCount_++;
  if (not loadReserve<int64_t>(di, di->op0(), di->op1()))
    return;

  unsigned size = 8;
  uint64_t resAddr = ldStPhysAddr1_;
  if (lrResSize_ > size)
    {
      // Snap reservation address to the closest smaller muliple of
      // the reservation size (assumed to be a power of 2).
      size = lrResSize_;
      resAddr &= ~uint64_t(size - 1);
    }

  makeLr(resAddr, size);
  lrSuccess_++;
}


template <typename URV>
void
Hart<URV>::execSc_d(const DecodedInst* di)
{
  bool enabled = isRv64() and (isRva() or isRvZalrsc());
  if (not enabled)
    {
      illegalInst(di);
      return;
    }

  std::unique_lock lock(memory_.amoMutex_);

  scPassed_ = false;   // For performance counters.

  uint32_t rd = di->op0(), rs1 = di->op1();
  URV value = intRegs_.read(di->op2());
  URV addr = intRegs_.read(rs1);
  scCount_++;

  bool ok = storeCondRel(di, addr, uint64_t(value));

  // If there is an exception then reservation may/may-not be dropped
  // depending on config.
  if (not keepReservOnScException_ or not hasException_)
    if (not perfApi_)
      cancelLr(CancelLrCause::SC); // Clear LR reservation (if any).

  if (ok)
    {
      memory_.invalidateOtherHartLr(hartIx_, ldStPhysAddr1_, 8);
      intRegs_.write(rd, 0); // success
      scSuccess_++;
      scPassed_ = true;
      return;
    }

  // If exception or trigger tripped then rd is not modified.
  if (breakpOrEnterDebugTripped() or hasException_)
    return;

  intRegs_.write(di->op0(), 1);  // fail
}


template <typename URV>
template <typename OP>
void
Hart<URV>::execAmo64Op(const DecodedInst* di, Pma::Attrib attrib, OP op)
{
  bool enabled = isRv64() and (isRva() or isRvZaamo());
  if (not enabled)
    {
      illegalInst(di);
      return;
    }

  // Lock mutex to serialize AMO instructions. Unlock automatically on
  // exit from this scope.
  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedValue = 0;
  URV rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV virtAddr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int64_t>(di, virtAddr, attrib, pa, gpa, loadedValue);
  if (loadOk)
    {
      URV addr = intRegs_.read(rs1);
      URV rdVal = loadedValue;
      URV rs2Val = intRegs_.read(rs2);
      URV result = op(rs2Val, rdVal);

      bool storeOk = store<uint64_t>(di, addr, result, false);

      if (storeOk and not breakpOrEnterDebugTripped())
	{
	  intRegs_.write(rd, rdVal);
	  ldStData_ = result;
	  ldStWrite_ = true;
	}
    }
}


template <typename URV>
void
Hart<URV>::execAmoadd_d(const DecodedInst* di)
{
  execAmo64Op(di, Pma::AmoOther, std::plus<URV>{});
}


template <typename URV>
void
Hart<URV>::execAmoswap_d(const DecodedInst* di)
{
  auto getFirst = [] (URV a, URV) -> URV {
    return a;
  };

  execAmo64Op(di, Pma::AmoSwap, getFirst);
}


template <typename URV>
void
Hart<URV>::execAmoxor_d(const DecodedInst* di)
{
  execAmo64Op(di, Pma::AmoLogical, std::bit_xor{});
}


template <typename URV>
void
Hart<URV>::execAmoor_d(const DecodedInst* di)
{
  execAmo64Op(di, Pma::AmoLogical, std::bit_or{});
}


template <typename URV>
void
Hart<URV>::execAmoand_d(const DecodedInst* di)
{
  execAmo64Op(di, Pma::AmoLogical, std::bit_and{});
}


template <typename URV>
void
Hart<URV>::execAmomin_d(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    auto sa = static_cast<int64_t>(a);
    auto sb = static_cast<int64_t>(b);
    return std::min(sa, sb);
  };
  execAmo64Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmominu_d(const DecodedInst* di)
{
  auto myMin = [] (URV a, URV b) -> URV {
    auto ua = static_cast<uint64_t>(a);
    auto ub = static_cast<uint64_t>(b);
    return std::min(ua, ub);
  };
  execAmo64Op(di, Pma::AmoOther, myMin);
}


template <typename URV>
void
Hart<URV>::execAmomax_d(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    auto sa = static_cast<int64_t>(a);
    auto sb = static_cast<int64_t>(b);
    return std::max(sa, sb);
  };
  execAmo64Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmomaxu_d(const DecodedInst* di)
{
  auto myMax = [] (URV a, URV b) -> URV {
    auto ua = static_cast<uint64_t>(a);
    auto ub = static_cast<uint64_t>(b);
    return std::max(ua, ub);
  };
  execAmo64Op(di, Pma::AmoOther, myMax);
}


template <typename URV>
void
Hart<URV>::execAmocas_w(const DecodedInst* di)
{
  if (not isRvZaamo() or not isRvzacas())
    {
      illegalInst(di);
      return;
    }

  // Lock mutex to serialize AMO instructions. Unlock automatically on
  // exit from this scope.
  std::unique_lock lock(memory_.amoMutex_);

  uint64_t loadedVal = 0;
  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  URV addr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int32_t>(di, addr, Pma::Attrib::AmoArith, pa, gpa, loadedVal);
  uint32_t temp = loadedVal;

  if (loadOk)
    {
      uint32_t rs2Val = intRegs_.read(rs2);
      uint32_t rdVal = intRegs_.read(rd);

      bool storeOk = true;
      if (temp == rdVal)
	storeOk = store<uint32_t>(di, addr, uint32_t(rs2Val), false);

      if (storeOk and not breakpOrEnterDebugTripped())
	{
	  SRV result = int32_t(temp);   // Sign extended in RV64
	  intRegs_.write(rd, result);
	}
    }
}


template <>
void
Hart<uint32_t>::execAmocas_d(const DecodedInst* di)
{
  if (not isRvZaamo() or not isRvzacas())
    {
      illegalInst(di);
      return;
    }

  // Lock mutex to serialize AMO instructions. Unlock automatically on
  // exit from this scope.
  std::unique_lock lock(memory_.amoMutex_);

  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  if ((rd & 1) == 1 or (rs2 & 1) == 1)
    {
      illegalInst(di);    // rd and rs2 must be even
      return;
    }

  Pma::Attrib attrib = Pma::AmoArith;

  uint32_t addr = intRegs_.read(rs1);

  URV mask = 0x7;
  bool misal = (addr & mask) != 0;

  using EC = ExceptionCause;
  uint64_t pmva = applyPointerMask(addr, false);
  auto cause = misalAtomicCauseAccessFault_ ? EC::STORE_ACC_FAULT : EC::STORE_ADDR_MISAL;

  // Only an address-misaligned exception may take priority over page faults and access
  // faults, and an access within a misaligned atomicity granule raises no alignment
  // exception: with access-fault reporting the address is translated and checked first.
  if (misal and misalHasPriority_ and not misalAtomicCauseAccessFault_)
    {
      initiateStoreException(di, cause, pmva, pmva);
      return;
    }

  uint64_t pa = 0, gpa = 0;
  uint64_t temp = 0;  // Value loaded by amoload.
  if (not amoLoad<int64_t>(di, addr, attrib, pa, gpa, temp))
    return;

  // Register pairs map to memory by address, as for the store below: rd and rs2 go with
  // the word at rs1, rd+1 and rs2+1 with the word at rs1+4. With big-endian data the word
  // at rs1 is the upper half of the doubleword read by amoLoad.
  uint32_t temp0 = bigEnd_ ? temp >> 32 : temp;
  uint32_t temp1 = bigEnd_ ? temp : temp >> 32;

  uint32_t rs2Val0 = intRegs_.read(rs2);
  uint32_t rs2Val1 = intRegs_.read(rs2 + 1);
  uint32_t rdVal0 = intRegs_.read(rd);
  uint32_t rdVal1 = intRegs_.read(rd + 1);
  if (rs2 == 0)
    rs2Val0 = rs2Val1 = 0;
  if (rd == 0)
    rdVal0 = rdVal1 = 0;

  bool storeOk = true;
  if (temp0 == rdVal0 and temp1 == rdVal1)
    {
      // The pair is one atomic access: a trigger must fire before either half is written.
      if (pairStoreTriggerTripped<uint32_t>(di, addr, rs2Val0, rs2Val1))
        return;
      storeOk = store<uint32_t>(di, addr, rs2Val0, false);
      storeOk = storeOk and store<uint32_t>(di, addr + 4, rs2Val1, false);
    }

  if (storeOk and not breakpOrEnterDebugTripped() and rd != 0)
    {
      intRegs_.write(rd, temp0);
      intRegs_.write(rd+1, temp1);
    }
}


template <>
void
Hart<uint64_t>::execAmocas_d(const DecodedInst* di)
{
  if (not isRvZaamo() or not isRvzacas())
    {
      illegalInst(di);
      return;
    }

  // Lock mutex to serialize AMO instructions. Unlock automatically on
  // exit from this scope.
  std::unique_lock lock(memory_.amoMutex_);

  uint32_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();

  Pma::Attrib attrib = Pma::Attrib::AmoArith;

  uint64_t temp = 0;
  uint64_t addr = intRegs_.read(rs1);
  uint64_t pa = 0, gpa = 0;
  bool loadOk = amoLoad<int64_t>(di, addr, attrib, pa, gpa, temp);

  if (loadOk)
    {
      uint64_t rs2Val = intRegs_.read(rs2);
      uint64_t rdVal = intRegs_.read(rd);

      bool storeOk = true;
      if (temp == rdVal)
	storeOk = store<uint64_t>(di, addr, rs2Val, false);

      if (storeOk and not breakpOrEnterDebugTripped())
	intRegs_.write(rd, temp);
    }
}


template <>
void
Hart<uint32_t>::execAmocas_q(const DecodedInst* di)
{
  illegalInst(di);
}


template <>
void
Hart<uint64_t>::execAmocas_q(const DecodedInst* di)
{
  if (not isRvZaamo() or not isRvzacas())
    {
      illegalInst(di);
      return;
    }

  // Lock mutex to serialize AMO instructions. Unlock automatically on
  // exit from this scope.
  std::unique_lock lock(memory_.amoMutex_);

  uint64_t rd = di->op0(), rs1 = di->op1(), rs2 = di->op2();
  if ((rd & 1) == 1 or (rs2 & 1) == 1)
    {
      illegalInst(di);    // rd and rs2 must be even
      return;
    }

  Pma::Attrib attrib = Pma::AmoArith;

  uint64_t vaddr = intRegs_.read(rs1);  // Virtual address

  URV mask = 0xf;
  bool misal = (vaddr & mask) != 0;

  using EC = ExceptionCause;
  uint64_t pmva = applyPointerMask(vaddr, false);
  auto cause = misalAtomicCauseAccessFault_ ? EC::STORE_ACC_FAULT : EC::STORE_ADDR_MISAL;

  // Only an address-misaligned exception may take priority over page faults and access
  // faults, and an access within a misaligned atomicity granule raises no alignment
  // exception: with access-fault reporting the address is translated and checked first.
  if (misal and misalHasPriority_ and not misalAtomicCauseAccessFault_)
    {
      initiateStoreException(di, cause, pmva, pmva);
      return;
    }

  uint64_t pa = 0, gpa = 0;

  // This is equivalent to amoload<uint128_t>
  bool loadOk = true;

  ldStAddr_ = vaddr;   // For reporting load addr in trace-mode.
  ldStFaultAddr_ = vaddr;
  ldStPhysAddr1_ = ldStAddr_;
  ldStPhysAddr2_ = ldStAddr_;
  ldStSize_ = 16;
  ldStAtomic_ = true;
  ldStWrite_ = false;   // Will change this later if amocas.q is successful.

  uint64_t lval0 = 0, lval1 = 0;  // Loaded values.

  if (hasActiveTrigger())
    ldStAddrTriggerHit(pmva, ldStSize_, TriggerTiming::Before, true /*isLoad*/,
                       true /*isStore*/);

  if (breakpOrEnterDebugTripped())
    loadOk = false;
  else
    {
      pa = gpa = vaddr;
      uint64_t faultAddr = pmva;
      auto cause = validateAmoAddr(pa, gpa, faultAddr, ldStSize_);
      ldStPhysAddr1_ = pa;
      ldStPhysAddr2_ = pa;

      if (cause == ExceptionCause::NONE)
        {
          Pma pma = pmaMgr_.accessPma(pa);
          // Check for non-cacheable pbmt
          pma = overridePmaWithPbmt(pma, virtMem_.lastEffectivePbmt());
          if (not pma.hasAttrib(attrib))
            cause = ExceptionCause::STORE_ACC_FAULT;
        }

      if (cause != ExceptionCause::NONE)
        {
          initiateStoreException(di, cause, faultAddr, gpa);
          loadOk = false;
        }
      else
        {
          bool hasOooVal0 = false, hasOooVal1 = false;
          unsigned dsize = sizeof(lval0);  // double word size, same size for lval1. 

          if (ooo_)   // Out of order execution (mcm or perfApi)
            {
              bool isVec = false;
              hasOooVal0 = getOooLoadValue(vaddr, pa, pa, dsize, isVec, lval0);
              hasOooVal1 = getOooLoadValue(vaddr, pa+dsize, pa+dsize, dsize, isVec, lval1);
            }

          if (not hasOooVal0)
            memRead(pa, pa, lval0);

          if (not hasOooVal1)
            memRead(pa+dsize, pa+dsize, lval1);
        }
    }

  if (not loadOk)
    return;

  // Address translation done. We should not be crossing a page boundary if atomic granule
  // is less than page size. Check misal in case it has low priority.
  if (misal)
    {
      using EC = ExceptionCause;

      auto pma = accessPma(pa);
      pma = overridePmaWithPbmt(pma, virtMem_.lastEffectivePbmt());
      if (auto mag = pma.misalAtomicGranule(); mag)
        {
          assert(mag <= pageSize());
          auto mask = ~uint64_t(mag - 1);
          if ((pa & mask) == ((pa + ldStSize_ - 1) & mask))
            cause = EC::NONE;
        }
      if (cause != EC::NONE)
        {
          initiateStoreException(di, cause, vaddr, gpa);
          return;
        }
    }

  uint64_t rs2Val0 = intRegs_.read(rs2);
  uint64_t rs2Val1 = intRegs_.read(rs2 + 1);
  uint64_t rdVal0 = intRegs_.read(rd);
  uint64_t rdVal1 = intRegs_.read(rd + 1);
  if (rs2 == 0)
    rs2Val0 = rs2Val1 = 0;
  if (rd == 0)
    rdVal0 = rdVal1 = 0;

  bool storeOk = true;
  if (lval0 == rdVal0 and lval1 == rdVal1)
    {
      // The pair is one atomic access: a trigger must fire before either half is written.
      if (pairStoreTriggerTripped<uint64_t>(di, vaddr, rs2Val0, rs2Val1))
        return;
      bool ok0 = store<uint64_t>(di, vaddr, rs2Val0, false);
      bool ok1 = store<uint64_t>(di, vaddr + 8, rs2Val1, false);
      assert(ok0 == ok1);
      storeOk = ok0 and ok1;

      if (storeOk)
        {
          ldStAddr_ = vaddr;
          ldStPhysAddr1_ = ldStPhysAddr2_ = pa;
          ldStSize_ = 16;
          ldStData_ = rs2Val0;
          ldStData2_ = rs2Val1;
        }
    }
  if (storeOk and not breakpOrEnterDebugTripped() and rd != 0)
    {
      intRegs_.write(rd, lval0);
      intRegs_.write(rd+1, lval1);
    }
}


template <typename URV>
void
Hart<URV>::execLb_aq(const DecodedInst* di)
{
  if (not isRvZalasr())
    {
      illegalInst(di);
      return;
    }

  loadReserve<int8_t>(di, di->op0(), di->op1());
}


template <typename URV>
void
Hart<URV>::execLh_aq(const DecodedInst* di)
{
  if (not isRvZalasr())
    {
      illegalInst(di);
      return;
    }

  loadReserve<int16_t>(di, di->op0(), di->op1());
}


template <typename URV>
void
Hart<URV>::execLw_aq(const DecodedInst* di)
{
  if (not isRvZalasr())
    {
      illegalInst(di);
      return;
    }

  loadReserve<int32_t>(di, di->op0(), di->op1());
}


template <typename URV>
void
Hart<URV>::execLd_aq(const DecodedInst* di)
{
  if (not isRvZalasr() or not isRv64())
    {
      illegalInst(di);
      return;
    }

  loadReserve<int64_t>(di, di->op0(), di->op1());
}


template <typename URV>
void
Hart<URV>::execSb_rl(const DecodedInst* di)
{
  if (not isRvZalasr())
    {
      illegalInst(di);
      return;
    }

  auto value = uint8_t(intRegs_.read(di->op0()));
  URV addr = intRegs_.read(di->op1());

  storeCondRel(di, addr, value);
}


template <typename URV>
void
Hart<URV>::execSh_rl(const DecodedInst* di)
{
  if (not isRvZalasr())
    {
      illegalInst(di);
      return;
    }

  auto value = uint16_t(intRegs_.read(di->op0()));
  URV addr = intRegs_.read(di->op1());

  storeCondRel(di, addr, value);
}


template <typename URV>
void
Hart<URV>::execSw_rl(const DecodedInst* di)
{
  if (not isRvZalasr())
    {
      illegalInst(di);
      return;
    }

  auto value = uint32_t(intRegs_.read(di->op0()));
  URV addr = intRegs_.read(di->op1());

  storeCondRel(di, addr, value);
}


template <typename URV>
void
Hart<URV>::execSd_rl(const DecodedInst* di)
{
  if (not isRvZalasr() or not isRv64())
    {
      illegalInst(di);
      return;
    }

  URV value = intRegs_.read(di->op0());
  URV addr = intRegs_.read(di->op1());

  storeCondRel(di, addr, value);
}


template class WdRiscv::Hart<uint32_t>;
template class WdRiscv::Hart<uint64_t>;
