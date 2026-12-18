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
#include <bitset>
#include <utility>
#include <vector>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <type_traits>
#include <functional>
#include <mutex>
#include <boost/circular_buffer.hpp>
#include <atomic>
#include <initializer_list>
#include "atomic_ref_fallback.hpp"
#include "aplic/Aplic.hpp"
#include "Aclic.hpp"
#include "iommu/Iommu.hpp"
#include "IntRegs.hpp"
#include "CsRegs.hpp"
#include "float-util.hpp"
#include "FpRegs.hpp"
#include "VecRegs.hpp"
#include "ZvtState.hpp"
#include "Memory.hpp"
#include "InstProfile.hpp"
#include "Syscall.hpp"
#include "PmpManager.hpp"
#include "virtual_memory/VirtMem.hpp"
#include "Isa.hpp"
#include "Decoder.hpp"
#include "Disassembler.hpp"
#include "DecodedInst.hpp"
#include "util.hpp"
#include "imsic/Imsic.hpp"
#include "Cache.hpp"
#include "pci/Pci.hpp"
#include "Stee.hpp"
#include "PmaskManager.hpp"


#if defined(__cpp_lib_atomic_ref)
using std::atomic_ref;
#else
using compat::atomic_ref;
#endif


namespace TT_PERF
{
  template <typename URV>
  class PerfApi;
}


namespace WdRiscv
{

  template <typename URV>
  class Mcm;
  

  class DecodedInst;
  class InstEntry;

  enum class InstId : uint32_t;

  enum class McmMem { Fetch, Data };

  /// Thrown by the simulator when a stop (store to to-host) is seen
  /// or when the target program reaches the exit system call.
  class CoreException : public std::exception
  {
  public:

    enum Type { Stop, Exit, Snapshot, RoiEntry, SnapshotAndStop };

    CoreException(Type type, const char* message = "", uint64_t value = 0)
      : type_(type), msg_(message), val_(value)
    { }

    const char* what() const noexcept override
    { return msg_; }

    Type type() const
    { return type_; }

    uint64_t value() const
    { return val_; }

  private:

    Type type_ = Stop;
    const char* msg_ = "";
    uint64_t val_ = 0;
  };


  /// Changes made by the execution of one instruction. Useful for
  /// test pattern generation.
  struct ChangeRecord
  {
    void clear()
    { *this = ChangeRecord(); }

    uint64_t newPc = 0;        // Value of pc after instruction execution.
    bool hasException = false; // True if instruction causes an exception.

    bool hasIntReg = false;    // True if there is an integer register change.
    unsigned intRegIx = 0;     // Number of changed integer register if any.
    uint64_t intRegValue = 0;  // Value of changed integer register if any.

    bool hasFpReg = false;     // True if there is an FP register change.
    unsigned fpRegIx = 0;      // Number of changed fp register if any.
    uint64_t fpRegValue = 0;   // Value of changed fp register if any.

    unsigned memSize = 0;      // Size of changed memory (0 if none).
    uint64_t memAddr = 0;      // Address of changed memory if any.
    uint64_t memValue = 0;     // Value of changed memory if any.

    // An exception will result in changing multiple CSRs.
    std::vector<CsrNumber> csrIx{};   // Numbers of changed CSRs if any.
    std::vector<uint64_t> csrValue{}; // Values of changed CSRs if any.
  };

  /// Model a RISCV hart with integer registers of type URV (uint32_t
  /// for 32-bit registers and uint64_t for 64-bit registers).
  template <typename URV_>
  class Hart
  {
  public:
    /// Alias the template parameter to allow it to be used outside this
    /// template.
    using URV = URV_;

    /// Signed register type corresponding to URV. For example, if URV
    /// is uint32_t, then SRV will be int32_t.
    using SRV = typename std::make_signed_t<URV>;

    /// Constructor: Define a hart with the given index (unique index
    /// within a system of cores -- see sysHartIndex method) and
    /// associate it with the given memory. The MHARTID is configured as
    /// a read-only CSR with a reset value of hartId.
    Hart(unsigned hartIx, URV hartId, unsigned numHarts, Memory& memory, MmRegs& mmr,
         Syscall<URV>& syscall, uint64_t& time);

    /// Destructor.
    ~Hart();

    /// Define the set of possible machine interrupts in priority order (high to low).
    void setMachineInterrupts(const std::vector<InterruptCause>& newInterrupts)
    { mInterrupts_ = newInterrupts; }

    /// Define the set of possible supervisor interrupts in priority order (high to low).
    void setSupervisorInterrupts(const std::vector<InterruptCause>& newInterrupts)
    { sInterrupts_ = newInterrupts; }

    /// Filter out from possible machine interrupts those interrupt that cannot become
    /// pending or enabled.
    void filterMachineInterrupts(bool verbose);

    /// Filter out from possible supervisor interrupts those interrupt that cannot become
    /// pending or enabled, but always allow SEI
    void filterSupervisorInterrupts(bool verbose);

    /// Return count of integer registers.
    unsigned intRegCount() const
    { return intRegs_.size(); }

    /// Define the set of possible non-maskable interrupts.
    void setNonMaskableInterrupts(const std::vector<uint64_t>& nmis)
    { nmInterrupts_ = nmis; }

    /// Return the name of the given integer register. Return an
    /// abi-name (e.g. sp) if abi names are enabled.
    std::string_view intRegName(unsigned regIx) const
    { return disas_.intRegName(regIx); }

    /// Return the name of the given floating point register. Return an
    /// abi-name (e.g. fa0) if abi names are enabled.
    std::string_view fpRegName(unsigned regIx) const
    { return disas_.fpRegName(regIx); }

    /// Return count of floating point registers. Return zero if
    /// extension f is not enabled.
    unsigned fpRegCount() const
    { return isRvf()? fpRegs_.size() : 0; }

    /// Return count of vector registers. Return zero if extension V or any of its
    /// Zve sub-extensions is not enabled.
    unsigned vecRegCount() const
    { return isRvvOrRvzve()? vecRegs_.size() : 0; }

    /// Return the vector register size. Return zero if V or any of its Zve
    /// sub-extensions is not enabled.
    unsigned vecRegSize() const
    { return isRvvOrRvzve()? vecRegs_.bytesPerRegister() : 0; }

    /// Return size of memory in bytes.
    uint64_t memorySize() const
    { return memory_.size(); }

    /// Return the value of the program counter.
    URV peekPc() const;

    /// Set the program counter to the given address.
    void pokePc(URV address);

    /// Set val to the value of integer register reg returning true on
    /// success. Return false leaving val unmodified if reg is out of
    /// bounds.
    bool peekIntReg(unsigned reg, URV& val) const;

    /// Set val to the value of integer register reg returning true on
    /// success. Return false leaving val unmodified if reg is out of
    /// bounds. If successful, set name to the register name.
    bool peekIntReg(unsigned reg, URV& val, std::string_view& name) const;

    /// Return to the value of integer register reg which must not be
    /// out of bounds (otherwise we trigger an assert).
    URV peekIntReg(unsigned reg) const;

    /// Set the given integer register, reg, to the given value
    /// returning true on success. Return false if reg is out of
    /// bound.
    bool pokeIntReg(unsigned reg, URV val);

    /// Set val to the bit-pattern of the value of the floating point
    /// register returning true on success. Return false leaving val
    /// unmodified if reg is out of bounds of if no floating point
    /// extension is enabled.
    bool peekFpReg(unsigned reg, uint64_t& val) const;

    /// Set val to the bit-pattern of the value of the floating point
    /// register (after unboxing that value if it is nan-boxed)
    /// returning true on success. Return false leaving val unmodified
    /// if reg is out of bounds of if no floating point extension is
    /// enabled.
    bool peekUnboxedFpReg(unsigned reg, uint64_t& val) const;

    /// Set the given FP register, reg, to the given value returning
    /// true on success. Return false if reg is out of bound.
    bool pokeFpReg(unsigned reg, uint64_t val);

    /// Set val to the value of the control and status register csr
    /// returning true on success. Return false leaving val unmodified
    /// if csr is out of bounds.
    [[nodiscard]] bool peekCsr(CsrNumber csr, URV& val) const
    { return csRegs_.peek(csr, val); }

    [[nodiscard]] bool peekCsr(CsrNumber csr, URV& val, bool virtMode) const
    { return csRegs_.peek(csr, val, virtMode); }

    /// Return value of the given csr.
    /// Return 0 if CSR is not implemented printing an error message unless
    /// quiet is true.
    URV peekCsr(CsrNumber csr, bool quiet = false) const;

    /// Set val, reset, writeMask, and pokeMask respectively to the
    /// value, reset-value, write-mask, poke-mask, and read-mask of
    /// the control and status register csr returning true on success.
    /// Return false leaving parameters unmodified if csr is out of bounds.
    bool peekCsr(CsrNumber csr, URV& val, URV& reset, URV& writeMask,
		 URV& pokeMask, URV& readMask) const
    { return peekCsr(csr, val, reset, writeMask, pokeMask, readMask, virtMode()); }

    bool peekCsr(CsrNumber csr, URV& val, URV& reset, URV& writeMask,
		 URV& pokeMask, URV& readMask, bool virtMode) const;

    /// Set val/name to the value/name of the control and status
    /// register csr returning true on success. Return false leaving
    /// val/name unmodified if csr is out of bounds.
    bool peekCsr(CsrNumber csr, URV& val, std::string_view& name) const;

    /// Set val to the value of the control and status register csr field
    /// returning true on success. Return false leaving val unmodified
    /// if csr is out of bounds.
    bool peekCsr(CsrNumber csr, std::string_view field, URV& val) const;

    /// Set the given control and status register, csr, to the given
    /// value returning true on success. Return false if csr is out of
    /// bound.
    bool pokeCsr(CsrNumber csr, URV val)
    { return pokeCsr(csr, val, virtMode()); }

    bool pokeCsr(CsrNumber csr, URV val, bool virtMode);

    /// Similar to pokeCsr but meant for server/interactive code: Keep
    /// track of external MIP pokes to avoid clobbering them with internal
    /// ones.
    bool externalPokeCsr(CsrNumber csr, URV val, bool virtMode)
    { if (csr == CsrNumber::MIP) mipPoked_ = true; return pokeCsr(csr, val, virtMode); }

    /// Put in value the bytes of the given vector register (most significant byte
    /// first). Return true on success, return false if reg is out of bounds.
    bool peekVecReg(unsigned reg, std::vector<uint8_t>& value) const;

    /// Put the bytes of the value in the given vector register. The first byte in value
    /// is more significant than the next. If value is smaller than vector register size, the
    /// vector register is padded with zeros on the most-significant side.
    bool pokeVecReg(unsigned reg, const std::vector<uint8_t>& value);

    /// Put in value the bytes of the given vector register (least significant byte
    /// first). Return true on success, return false if reg is out of bounds.
    bool peekVecRegLsb(unsigned reg, std::vector<uint8_t>& value) const;

    /// Put the bytes of value in the given vector register. The first byte in value
    /// should be the least significant. If value is smaller than vector register size, it
    /// is padded with zeros on the most-significant side.
    bool pokeVecRegLsb(unsigned reg, const std::vector<uint8_t>& value);

    /// Similar to above but with a span instead of a vector.
    bool pokeVecRegLsb(unsigned reg, const std::span<const uint8_t>& value);

    /// Find the integer register with the given name (which may
    /// represent an integer or a symbolic name). Set num to the
    /// number of the corresponding register if found. Return true on
    /// success and false if no such register.
    bool findIntReg(std::string_view name, unsigned& num) const;

    /// Find the floating point with the given name.  Set num to the
    /// number of the corresponding register if found. Return true on
    /// success and false if no such register.
    bool findFpReg(std::string_view name, unsigned& num) const;

    /// Find vector register by name. See findFpReg.
    bool findVecReg(std::string_view name, unsigned& num) const;

    /// Find the control and status register with the given name
    /// (which may represent an integer or a symbolic name). Return
    /// pointer to CSR on success and nullptr if no such register.
    Csr<URV>* findCsr(std::string_view name);

    /// Find the control and status register with the given number.
    /// Return pointer to CSR on success and nullptr if no such
    /// register.
    const Csr<URV>* findCsr(CsrNumber number) const
    { return csRegs_.findCsr(number); }

    /// Find the control and status register with the given number.
    /// Return pointer to CSR on success and nullptr if no such
    /// register.
    Csr<URV>* findCsr(CsrNumber number)
    { return csRegs_.findCsr(number); }

    /// Configure given CSR. Return true on success and false if no such CSR.
    bool configCsrByUser(std::string_view name, bool implemented, URV resetValue, URV mask,
			 URV pokeMask, bool isDebug, bool isHExt);

    /// Configure given CSR. Return true on success and false if no such CSR.
    bool configCsr(std::string_view name, bool implemented, URV resetValue, URV mask,
		   URV pokeMask);

    /// Define a new CSR (beyond the standard CSRs defined by the
    /// RISCV spec). Return true on success and false if name/number
    /// already in use.
    bool defineCsr(std::string name, CsrNumber number, bool implemented, URV resetValue,
		   URV mask, URV pokeMask);

    /// Configure given trigger with given reset values, write and
    /// poke masks. Return true on success and false on failure.
    bool configTrigger(unsigned trigger,
                       const std::vector<uint64_t>& resets,
		       const std::vector<uint64_t>& masks,
		       const std::vector<uint64_t>& pokeMasks)
    {
      bool ok = csRegs_.configTrigger(trigger, resets, masks, pokeMasks);
      updateCachedTriggerState();
      return ok;
    }

    /// Define the set of supported trigger types.
    bool setSupportedTriggerTypes(const std::vector<std::string>& types)
    { return csRegs_.triggers_.setSupportedTypes(types); }


    /// Define the set of supported trigger actions.
    bool setSupportedTriggerActions(const std::vector<std::string>& actions)
    { return csRegs_.triggers_.setSupportedActions(actions); }

    /// Define the set of supported trigger actions for the given trigger type.
    bool setSupportedTriggerActions(const std::string& type,
                                    const std::vector<std::string>& actions)
    { return csRegs_.triggers_.setSupportedActions(type, actions); }

    /// Enable the extensions defined by the given string. If
    /// updateMisa is true then the MISA CSR reset value is updated to
    /// enable the extensions defined by the given string (this is done
    /// for linux/newlib emulation).
    bool configIsa(std::string_view string, bool updateMisa);

    /// Check the ISA string against the config file: Za64rs requires a reservation size of
    /// at most 64 bytes and H requires Sv39 (RV64) or Sv32 (RV32). Return true if the checks
    /// pass. Called by configIsa, or, if the config masks override the default masks, by
    /// HartConfig::configHarts after the config file is applied.
    bool checkIsaConfig();

    /// If flag is true, the CSR masks of the configuration file override the default masks
    /// (configIsa is then called before the CSR configuration is applied and the Bare-only
    /// MSTATUS clearing is done by clearBareOnlyMstatusBits). Default is false.
    void setCsrConfigMasksOverrideDefault(bool flag)
    { csrMasksOverride_ = flag; }

    /// If only Bare address translation is supported (call after the configured
    /// translation modes are applied), make MSTATUS/SSTATUS SUM, MXR and TVM read-only
    /// zero by clearing them from the write and poke masks. The predicate takes a CSR
    /// number and a flag (true for the poke mask, false for the write mask) and returns
    /// true if the user configuration file defines that mask: it is then left alone.
    void clearBareOnlyMstatusBits(const std::function<bool(CsrNumber, bool)>& userDefined);

    /// Enable/disable matching all addresses in a load/store access
    /// for debug triggering.
    void configAllDataAddrTrigger(bool flag)
    { csRegs_.configAllDataAddrTrigger(flag); }

    /// Enable/disable matching all addresses in a instruction fetch
    /// access for debug triggering.
    void configAllInstrAddrTrigger(bool flag)
    { csRegs_.configAllInstrAddrTrigger(flag); }

    /// Enable/disable matching all addresses in a load/store access for debug triggering
    /// and a particular match type.
    void configAllDataAddrTrigger(unsigned matchType, bool flag)
    { csRegs_.configAllDataAddrTrigger(matchType, flag); }

    /// Enable/disable matching all addresses in a instruction fetch access for debug
    /// triggering.
    void configAllInstrAddrTrigger(unsigned matchType, bool flag)
    { csRegs_.configAllInstrAddrTrigger(matchType, flag); }

    /// Enable use of TCONTROL CSR to control triggers firing in machine mode.
    void configTriggerUseTcontrol(bool flag)
    { csRegs_.enableTcontrol(flag); }

    /// Set the maximum NAPOT range with maskmax. Return false if maskMax is not in 1 to
    /// XLEN-1.
    bool configTriggerNapotMaskMax(unsigned maskMax)
    { return csRegs_.triggers_.configNapotMaskMax(maskMax); }

    /// WARL behavior of trigger action.
    void configTriggerClearUnsupportedAction(bool flag)
    { csRegs_.triggers_.configClearUnsupportedAction(flag); }

    /// Set the read mask of the TDATA1 component of a triger when the trigger type is
    /// disabled (15): internal value of TDATA1 is anded with this mask on CSR
    /// read. Default value makes most significant 5 bits of TDATA1 visible and the
    /// remaining bits 0.
    void configDisabledTriggerReadMask(URV mask)
    { csRegs_.triggers_.setDisabledReadMask(mask); }

    /// If flag is true, then clear the bits of tdata1 (except for type and dmode) whenever
    /// a CSR instruction attempts to write it and the incoming type field is "disabled".
    void configClearTdata1OnDisabled(bool flag)
    { csRegs_.triggers_.clearTdata1OnDisabled(flag); }

    /// If flag is true, then the breakpoint of an address trigger reports in xtval the
    /// effective address of the access. Otherwise it reports the lowest address of the
    /// access that matched the trigger.
    void configAddrTrigsReportEa(bool flag)
    { addrTrigsReportEa_ = flag; }

    /// Set the size (2 or 4) an instruction address trigger takes an instruction to have
    /// when its first halfword cannot be read (fault before the fetch). Return false,
    /// changing nothing, for any other size.
    bool configTriggerUnreadableInstSize(unsigned size)
    {
      if (size != 2 and size != 4)
        return false;
      unreadableInstTrigSize_ = size;
      return true;
    }

    /// Restrict the match values (match field of mcontrol/mcontrol6) the triggers
    /// support; a write of any other value stores 0 (equal). Return false, changing
    /// nothing, if a value is reserved or 0 is missing.
    bool configTriggerSupportedMatches(const std::vector<unsigned>& matches)
    { return csRegs_.triggers_.configSupportedMatches(matches); }

    /// Configure machine mode performance counters returning true on
    /// success and false on failure. N consecutive counters starting
    /// at MHPMCOUNTER3/MHPMCOUNTER3H are made read/write. The
    /// remaining counters are made write-any read-zero. For each
    /// counter that is made read-write the corresponding MHPMEVENT is
    /// made read-write otherwise it is make write-any read-zero.
    /// The cof flag indicates whether or not counter-overflow extension
    /// is enabled.
    bool configMachineModePerfCounters(unsigned n, bool cof);

    /// Configure user mode performance counters returning true on
    /// success and false on failure. N cannot exceed the number of machine
    /// mode performance registers. First N performance counters are configured
    /// as readable, the remaining ones are made read-zero.
    bool configUserModePerfCounters(unsigned n);

    /// Set the maximum event id that can be written to the MHPMEVENT
    /// registers. Larger values are replaced by this max-value before
    /// being written to the MHPMEVENT registers. Return true on
    /// success and false on failure.
    void configMachineModeMaxPerfEvent(uint64_t maxId)
    { csRegs_.setMaxEventId(maxId); }

    /// Configure valid event. If this is used then events outside the
    /// given vector are replaced by zero before being assigned to an
    /// MHPMEVENT register. Otherwise, events greater that
    /// max-event-id are clamped to max-event-id before being assigned
    /// to an MHPMEVENT register.
    void configPerfEvents(std::vector<unsigned>& eventVec)
    { csRegs_.configPerfEvents(eventVec); }

    /// Map the give user event number to the given internal event id.
    /// When the given user number is written to an mphpmevent csr, then
    /// the corresponding event-id is associated with the event counter csr.
    void configEventNumber(URV userNumber, EventNumber eventId)
    { csRegs_.mPerfRegs_.configEventNumber(userNumber, eventId); }

    /// Configure the address translation modes supported by this hart.
    void configAddressTranslationModes(const std::vector<VirtMem::Mode>& modes)
    { virtMem_.setSupportedModes(modes); }

    /// Configure the address translation pointer masking modes supported by this hart.
    void configAddressTranslationPmms(const std::vector<PmaskManager::Mode>& pmms)
    { pmaskManager_.setSupportedModes(pmms); }

    /// Enable delivery of MTIP interrupt. Test-bench will disable this and
    /// poke MIP.MTIP to deliver timer interrupts.
    void enableMtip(bool flag)
    { mtipEnabled_ = flag; markTimerStale(); }

    /// Enable delivery of STIP interrupt from the stimecmp comparator (Sstc).
    /// Test-bench will disable this and poke MIP.STIP to deliver supervisor
    /// timer interrupts.
    void enableStip(bool flag)
    { stipEnabled_ = flag; markTimerStale(); }

    /// When true, map illegal mstatus.MPP / mnstatus.MNPP / dcsr.PRV/V encodings to the
    /// lowest implemented privilege (legacy Whisper). Default false keeps the
    /// previous field value when it is still legal (RTL).
    void setMapIllegalPrivilegeToLowest(bool flag)
    { csRegs_.setMapIllegalPrivilegeToLowest(flag); }

    /// Enable support for ebreak semi-hosting.  See ebreak documentation in the
    /// unprivileged spec.
    void enableSemihosting(bool flag)
    { semihostOn_ = flag; }

    /// Enable whisper HINT ops for various functions.
    void enableHintOps(bool flag)
    { hintOps_ = flag; }

    /// Enable speculatively marking G-stage page tables dirty for non-leaf
    /// PTEs.
    void enableDirtyGForVsNonleaf(bool flag)
    { virtMem_.enableDirtyGForVsNonleaf(flag); }

    /// Enable page based memory types.
    void enableTranslationPbmt(bool flag)
    { enableExtension(RvExtension::Svpbmt, flag); updateTranslationPbmt(); }

    /// Enable Svinval extension.
    void enableSvinval(bool flag)
    { enableExtension(RvExtension::Svinval, flag); }

    /// Enable Svadu extension.
    void enableTranslationAdu(bool flag)
    { enableExtension(RvExtension::Svadu, flag); updateTranslationAdu(); }

    /// Called when Svpbmt configuration changes. Enable/disable pbmt in
    /// virtual memory class.
    void updateTranslationPbmt()
    {
      bool flag = extensionIsEnabled(RvExtension::Svpbmt);
      csRegs_.enableSvpbmt(flag);

      auto menv = csRegs_.getImplementedCsr(CsrNumber::MENVCFG);
      if (menv)
	flag = flag and csRegs_.menvcfgPbmte();
      virtMem_.enablePbmt(flag);
      auto henv = csRegs_.getImplementedCsr(CsrNumber::HENVCFG);
      if (henv)
        flag = flag and csRegs_.henvcfgPbmte();
      virtMem_.enableVsPbmt(flag);
    }

    /// Called when Svadu configuration changes. Enable/disable A/D
    /// hardware updates.
    void updateTranslationAdu()
    {
      bool flag = extensionIsEnabled(RvExtension::Svadu);
      csRegs_.enableSvadu(flag);
      if (not flag)
	{
	  // Hardware access/dirty update extension is not enabled.
	  virtMem_.setFaultOnFirstAccess(true);
	  virtMem_.setFaultOnFirstAccessStage2(true);
	  return;
	}

      // Extension is enabled.
      virtMem_.setFaultOnFirstAccess(false);
      virtMem_.setFaultOnFirstAccessStage1(false);
      virtMem_.setFaultOnFirstAccessStage2(false);

      // And further controlled by menvcfg/henvcfg.
      auto menv = csRegs_.getImplementedCsr(CsrNumber::MENVCFG);
      if (menv)
	{
	  bool adu = csRegs_.menvcfgAdue();
	  virtMem_.setFaultOnFirstAccess(not adu);
	  virtMem_.setFaultOnFirstAccessStage2(not adu);
	}
      auto henv = csRegs_.getImplementedCsr(CsrNumber::HENVCFG);
      if (henv)
	{
	  bool adu = csRegs_.henvcfgAdue();
	  virtMem_.setFaultOnFirstAccessStage1(not adu);
	}
    }

    /// Called when pointer masking configuration changes.
    void updateTranslationPmm()
    {
      using PM = PrivilegeMode;

      pointerMaskOn_ = isRvSmmpm() or isRvSsnpm() or isRvSmnpm();

      if (isRvSmmpm())
        {
          uint8_t pmm = csRegs_.mseccfgPmm();
          pmaskManager_.enablePointerMasking(PmaskManager::Mode(pmm), PM::Machine, false);
        }

      if (isRvSsnpm())
        {
          uint8_t pmm = csRegs_.senvcfgPmm();
          if (isRvu())
            pmaskManager_.enablePointerMasking(PmaskManager::Mode(pmm), PM::User, false);

          pmm = csRegs_.henvcfgPmm();
          if (isRvh())
            pmaskManager_.enablePointerMasking(PmaskManager::Mode(pmm), PM::Supervisor, true);
        }

      if (isRvSmnpm())
        {
          uint8_t pmm = csRegs_.menvcfgPmm();
          if (isRvs())
            pmaskManager_.enablePointerMasking(PmaskManager::Mode(pmm), PM::Supervisor, false);
          else if (isRvu())
            pmaskManager_.enablePointerMasking(PmaskManager::Mode(pmm), PM::User, false);
        }
    }

    /// Called when landing pad configuration changes.
    void updateLandingPadEnable()
    {
      if (not isRvZicfilp())
        return;

      mLpEnabled_ = csRegs_.mseccfgMlpe();
      if (isRvs())
        {
          sLpEnabled_ = csRegs_.menvcfgLpe();
          if (isRvu())
            uLpEnabled_ = csRegs_.senvcfgLpe();
          if (isRvh())
            vsLpEnabled_ = csRegs_.henvcfgLpe();
        }
      else
        {
          if (isRvu())
            uLpEnabled_ = csRegs_.menvcfgLpe();
        }
    }

    /// Given the privilege and virtual mode, determines if landing
    /// pad is enabled.
    bool isLandingPadEnabled(PrivilegeMode mode, bool virt)
    {
      return (mode == PrivilegeMode::Machine and mLpEnabled_) or
             (mode == PrivilegeMode::Supervisor and not virt and sLpEnabled_) or
             (mode == PrivilegeMode::Supervisor and virt and vsLpEnabled_) or
             (mode == PrivilegeMode::User and uLpEnabled_);
    }

    /// Called when shadow stack configuration changes.
    void updateShadowStackEnable()
    {
      if (isRvs())
        {
          sSsEnabled_ = csRegs_.menvcfgSse();
          if (isRvh())
            vsSsEnabled_ = csRegs_.henvcfgSse();
          if (isRvu())
            uSsEnabled_ = csRegs_.menvcfgSse() and csRegs_.senvcfgSse();
          virtMem_.enableSs(sSsEnabled_);
          virtMem_.enableVsSs(vsSsEnabled_);
          invalidateDecodeCache();
        }
      else
        {
          // Zicfiss: when S-mode is not implemented, xSSE is 0 in every mode, regardless
          // of menvcfg.SSE.
          uSsEnabled_ = false;
        }
    }

    /// Given the privilege and virtual mode, determines if shadow
    /// stack is enabled.
    bool isShadowStackEnabled(PrivilegeMode mode, bool virt)
    {
      if (not shadowStackOn_)
        return false;
      if (mode == PrivilegeMode::Machine)
        return false;  // Shadow stack NOT supported in M-mode (xSSE always 0)
      if (not isRvs())
        return false;  // Without S-mode xSSE is 0 in every mode.

      // Effective xSSE selection (RISC-V CFI/Zicfiss):
      // - S:  xSSE = menvcfg.SSE
      // - U:  xSSE = menvcfg.SSE & senvcfg.SSE
      // - VS: xSSE = menvcfg.SSE & henvcfg.SSE
      // - VU: xSSE = henvcfg.SSE & senvcfg.SSE
      bool menv = csRegs_.menvcfgSse();
      bool henv = csRegs_.henvcfgSse();
      bool senv = csRegs_.senvcfgSse();

      if (mode == PrivilegeMode::Supervisor)
        return virt ? (menv and henv) : menv;

      if (mode == PrivilegeMode::User)
        {
          if (virt)
            return henv and senv;
          return menv and senv;
        }

      return false;
    }

    /// Applies pointer mask w.r.t. effective privilege mode, effective
    /// virtual mode, and type of load/store instruction.
    inline
    uint64_t applyPointerMask(uint64_t addr, bool isLoad, bool hyper = false) const
    {
      if (not pointerMaskOn_)
        return addr;
      return applyPointerMask_(addr, isLoad, hyper);
    }

    // Helper to applyPointerMask.
    uint64_t applyPointerMask_(uint64_t addr, bool isLoad, bool hyper) const
    {
      auto [pm, virt] = effLdStMode(hyper);
      bool bare = virtMem_.mode() == VirtMem::Mode::Bare;
      if (virt)
        {
          bare = virtMem_.vsMode() == VirtMem::Mode::Bare;
          if (virtMem_.execReadable() or virtMem_.stage1ExecReadable())
            return addr;   // If MXR (mstatus or vsstatus), pointer masking does not apply.
        }
      else if (pm != PrivilegeMode::Machine and virtMem_.execReadable())
        return addr;  // If MXR, pointer masking does not apply. MXR has no effect in M-mode.
      return pmaskManager_.applyPointerMask(addr, pm, virt, isLoad, bare);
    }

    /// Determines the load/store instruction's effective privilege mode
    /// and effective virtual mode.
    std::pair<PrivilegeMode, bool> effLdStMode(bool hyper = false) const
    {
      using PM = PrivilegeMode;
      PM pm = privilegeMode();
      bool virt = virtMode();
      if (mstatusMprv() and pm == PM::Machine and not nmieOverridesMprv()
          and not debugModeOverridesMprv())
        {
          pm = mstatusMpp();
          virt = mstatus_.bits_.MPV;
          if (pm == PM::Machine)
            virt = false;
        }

      if (hyper)
        {
          assert(not virtMode());
          pm = hstatus_.bits_.SPVP ? PM::Supervisor : PM::User;
          virt = true;
        }
      return {pm, virt};
    }

    /// Enable page translation naturally aligned power of 2 page sizes.
    void enableTranslationNapot(bool flag)
    { enableExtension(RvExtension::Svnapot, flag); virtMem_.enableNapot(flag); }

    /// Do not consider lr and sc instructions as load/store events for
    /// performance counter when flag is false. Do consider them when
    /// flag is true.
    void perfCountAtomicLoadStore(bool flag)
    { decoder_.perfCountAtomicLoadStore(flag); }

    /// Do not consider flw,fsw,fld,fsd...c instructions as load/store
    /// events for performance counter when flag is false. Do consider
    /// them when flag is true.
    void perfCountFpLoadStore(bool flag)
    { decoder_.perfCountFpLoadStore(flag); }

    /// Do not consider flw,fsw,fld,fsd...c instructions as floating point instruction
    /// events for performance counter when flag is false. Do consider them when flag is
    /// true.
    void perfCountFpLoadStoreAsFp(bool flag)
    { fpLdStCountAsFp_ = flag; }

    /// Do not consider vle8.v, vse8.v... instructions as vector instruction events for
    /// performance counter when flag is false. Do consider them when flag is true.
    void perfCountVecLoadStoreAsVec(bool flag)
    { vecLdStCountAsVec_ = flag; }

    /// Configure vector unit of this hart.
    void configVector(unsigned bytesPerVec, unsigned minBytesPerElem,
		      unsigned maxBytesPerElem,
                      std::unordered_map<GroupMultiplier, unsigned>* minSewPerLmul,
		      std::unordered_map<GroupMultiplier, unsigned>* maxSewPerLmul)
    { vecRegs_.config(bytesPerVec, minBytesPerElem, maxBytesPerElem, minSewPerLmul, maxSewPerLmul); }

    /// Configure mask agnostic policy. Allones if flag is true, undisturb if false.
    void configMaskAgnosticAllOnes(bool flag)
    { vecRegs_.configMaskAgnosticAllOnes(flag); }

    /// Configure tail agnostic policy. Allones if flag is true, undisturb if false.
    void configTailAgnosticAllOnes(bool flag)
    { vecRegs_.configTailAgnosticAllOnes(flag); }

    /// When flag=true, instructions with destination/source overlap and differing element
    /// widths will execute with mask agnostic and tail agnostic policies regardless of
    /// VTYPE as recommended by the spec. When flag=false, such instructions will follow
    /// the mask/tail policy of VTYPE which is legal since a policy of preserve is
    /// compatible with a policy of agnostic.
    void configAgnosticOverrideForOverlap(bool flag)
    { vecRegs_.configAgnosticOverrideForOverlap(flag); }

    /// Configure partial vector load segment update. If flag is false, then none of a
    /// segment fields are committed if any field encounters an exception.
    void configVecPartialSegLoad(bool flag)
    { vecRegs_.configPartialSegLoad(flag); }

    /// Configure partial vector store segment update. If flag is false, then none of a
    /// segment fields are committed if any field encounters an exception.
    void configVecPartialSegStore(bool flag)
    { vecRegs_.configPartialSegStore(flag); }

    /// Return currently configured element width
    ElementWidth elemWidth() const
    { return vecRegs_.elemWidth(); }

    /// Return currently configured group multiplier
    GroupMultiplier groupMultiplier() const
    { return vecRegs_.groupMultiplier(); }

     /// Get per-operand EMUL information of last instruction executed.
     unsigned vecOpEmul(unsigned op) const
     { return vecRegs_.getOpEmul(op); }

    /// Configure the load-reserve reservation size in bytes.
    /// A size smaller than 4/8 in rv32/rv64 has the effect of 4/8.
    void configReservationSize(unsigned size)
    { lrResSize_ = size; }

    /// Configure SC.W/D to keep/drop (flag=true/false) reservation on
    /// exceptions in SC.W/D.
    void keepReservationOnScException(bool flag)
    { keepReservOnScException_ = flag; }

    /// If flag is true, a page table walk (implicit access to a PTE) that targets an
    /// IO region faults. Otherwise PTEs in IO regions are accessed normally.
    void configNoPtesInIo(bool flag)
    { noPtesInIo_ = flag; }

    /// If flag is true, a page table walk (implicit access to a PTE) that targets a
    /// non-cacheable (NC) region faults.  Otherwise PTEs in NC regions are accessed
    /// normally.
    void configNoPtesInNc(bool flag)
    { noPtesInNc_ = flag; }

    /// Get the values of the three components of the given debug
    /// trigger. Return true on success and false if trigger is out of
    /// bounds.
    bool peekTrigger(unsigned trigger, uint64_t& data1, uint64_t& data2,
                     uint64_t& data3) const
    { return csRegs_.peekTrigger(trigger, data1, data2, data3); }

    /// Get the values of the three components of the given debug
    /// trigger as well as the components write and poke masks. Return
    /// true on success and false if trigger is out of bounds.
    bool peekTrigger(unsigned trigger,
                     uint64_t& val1, uint64_t& val2, uint64_t& val3,
		     uint64_t& wm1, uint64_t& wm2, uint64_t& wm3,
		     uint64_t& pm1, uint64_t& pm2, uint64_t& pm3) const
    { return csRegs_.peekTrigger(trigger, val1, val2, val3, wm1, wm2, wm3,
				 pm1, pm2, pm3); }

    /// Set the values of the three components of the given debug
    /// trigger. Return true on success and false if trigger is out of
    /// bounds.
    bool pokeTrigger(URV trigger, URV data1, URV data2, URV data3)
    {
      bool ok = csRegs_.pokeTrigger(trigger, data1, data2, data3);
      updateCachedTriggerState();
      return ok;
    }

    /// Fill given vector (cleared on entry) with the numbers of
    /// implemented CSRs.
    void getImplementedCsrs(std::vector<CsrNumber>& vec) const;

    /// Reset this hart. Reset all CSRs to their initial value. Reset all
    /// integer registers to zero. Reset PC to the reset-pc as
    /// defined by defineResetPc (default is zero).
    void reset(bool resetMemoryMappedRegisters = false);

    /// Run fetch-decode-execute loop. If a stop address (see
    /// setStopAddress) is defined, stop when the program counter
    /// reaches that address. If a tohost address is defined (see
    /// setToHostAdress), stop when a store instruction writes into
    /// that address. If given file is non-null, then print to that
    /// file a record for each executed instruction.
    bool run(FILE* file = nullptr);

    /// Run one instruction at the current program counter. Update
    /// program counter. If file is non-null then print thereon
    /// tracing information related to the executed instruction.
    void singleStep(FILE* file = nullptr);

    /// Same as above but decoded instruction information is placed
    /// in given di object.
    void singleStep(DecodedInst& di, FILE* file = nullptr);

    /// Run until the program counter reaches the given address. Do
    /// execute the instruction at that address. If file is non-null
    /// then print thereon tracing information after each executed
    /// instruction. Similar to method run with respect to tohost.
    bool runUntilAddress(uint64_t address, FILE* file = nullptr);

    /// Helper to runUntiAddress: Same as runUntilAddress but does not
    /// print run-time and instructions per second.
    bool untilAddress(uint64_t address, FILE* file = nullptr);

    /// Helper to single step N times. Returns false if program terminated
    /// with failing condition and true otherwise. Sets stop
    /// if program is "finished".
    bool runSteps(uint64_t steps, bool& stop, FILE* file = nullptr);

    /// Define the program counter value at which the run method will
    /// stop.
    void setStopAddress(URV address)
    { stopAddr_ = address; stopAddrValid_ = true; }

    /// Undefine stop address (see setStopAddress).
    void clearStopAddress()
    { stopAddrValid_ = false; }

    /// Define the memory address corresponding to console io. Reading
    /// (lw/lh/lb) or writing (sw/sh/sb) from/to that address
    /// reads/writes a byte to/from the console.
    void setConsoleIo(URV address)
    { conIo_ = address; conIoValid_ = true; }

    /// Do not use console io address for input if flag is false:
    /// Loads from that address simply return last value stored there.
    void enableConsoleInput(bool flag)
    { enableConIn_ = flag; }

    /// Undefine console io address (see setConsoleIo).
    void clearConsoleIo()
    { conIoValid_ = false; }

    /// Console output gets directed to given file.
    void setConsoleOutput(util::file::SharedFile out)
    { consoleOut_ = std::move(out); }

    /// If a console io memory mapped location is defined then put its
    /// address in address and return true; otherwise, return false
    /// leaving address unmodified.
    bool getConsoleIo(URV& address) const
    { if (conIoValid_) address = conIo_; return conIoValid_; }

    /// Start logging at the given instruction rank.
    void setLogStart(uint64_t rank)
    { logStart_ = rank; }

    /// Set whether this hart owns its trace file.
    void setOwnTrace(bool flag)
    { ownTrace_ = flag; }

    /// Define memory mapped locations for CLINT.
    void configAclint(uint64_t base, uint64_t size, uint64_t mswiOffset, bool hasMswi,
                      uint64_t mtimeCmpOffset, uint64_t mtimeOffset, bool hasMtimer,
		      bool softwareInterruptOnReset, bool deliverInterrupts,
                      std::function<Hart<URV>*(unsigned ix)> indexToHart)
    {
      aclintBase_ = base;
      aclintSize_ = size;

      if (hasMswi)
        {
          aclintSwStart_ = mswiOffset;
          aclintSwEnd_ = mswiOffset + 0x4000;
        }

      if (hasMtimer)
        {
          aclintMtimeCmpStart_ = mtimeCmpOffset;
          aclintMtimeCmpEnd_ = mtimeCmpOffset + 0x8000;
          aclintMtimeStart_ = mtimeOffset;
          aclintMtimeEnd_ = mtimeOffset + 0x8;
        }
      aclintSiOnReset_ = softwareInterruptOnReset;
      aclintDeliverInterrupts_ = deliverInterrupts;
      indexToHart_ = indexToHart;
    }

    /// Define an offset to be artificially added to a time compare register of ACLINT
    /// whenever such register is written by a store instruction. this is used to reduce
    /// the frequency of timer interrupts and is relevant for booting a Linux image
    /// (Whisper uses the instruction count to fake a timer value and that is too fast for
    /// Linux which expect a much lower frequency for its timer).
    void setAclintAdjustTimeCompare(uint64_t offset)
    { aclintAdjustTimeCmp_ = offset; }

    /// Enable/disable interrupt delivery by the ACLINT device.
    void setAclintDeliverInterrupts(bool flag)
    { aclintDeliverInterrupts_ = flag; markTimerStale(); }

    /// Define the simple interrupt generator: a 32-byte region at the given address that
    /// raises and lowers platform interrupts on stores (see README).
    void configInterruptGenerator(uint64_t base)
    {
      intGenBase_ = base;
      intGenSize_ = 0x20;
      canReceiveInterrupts_ = true;
    }

    /// Set the output file in which to dump the state of accessed
    /// memory lines. Return true on success and false if file cannot
    /// be opened.
    void setInitialStateFile(const util::file::SharedFile& file)
    { initStateFile_ = file; }

    /// Disassemble given instruction putting results into the given
    /// string.
    void disassembleInst(uint32_t inst, std::string& str)
    { disas_.disassembleInst(inst, decoder_, str); }

    /// Disassemble given instruction putting results into the given
    /// string.
    void disassembleInst(const DecodedInst& di, std::string& str)
    { disas_.disassembleInst(di, str); }

    /// Decode given instruction returning a pointer to the
    /// instruction information and filling op0, op1 and op2 with the
    /// corresponding operand specifier values. For example, if inst
    /// is the instruction code for "addi r3, r4, 77", then the
    /// returned value would correspond to addi and op0, op1 and op2
    /// will be set to 3, 4, and 77 respectively. If an instruction
    /// has fewer than 3 operands then only a subset of op0, op1 and
    /// op2 will be set. If inst is not a valid instruction , then we
    /// return a reference to the illegal-instruction info.
    const InstEntry& decode(uint32_t inst, uint32_t& op0, uint32_t& op1,
			    uint32_t& op2, uint32_t& op3)
    { return decoder_.decode(inst, op0, op1, op2, op3); }

    /// Similar to the preceding decode method but with decoded data
    /// placed in the given DecodedInst object.
    void decode(URV addr, uint64_t physAddr, uint32_t inst, DecodedInst& di)
    {
      decoder_.decode(addr, physAddr, inst, di);
      if (di.isMop())
        di.setShadowStack(isShadowStackEnabled(privilegeMode(), virtMode()));
    }

    /// Return the 32-bit instruction corresponding to the given 16-bit
    /// compressed instruction. Return an illegal 32-bit opcode if given
    /// 16-bit code is not a valid compressed instruction.
    uint32_t expandCompressedInst(uint16_t inst) const
    { return decoder_.expandCompressedInst(inst); }

    /// Return the instruction table entry associated with the given
    /// instruction id. Return illegal instruction entry id is out of
    /// bounds.
    const InstEntry& getInstructionEntry(InstId id) const
    { return decoder_.getInstructionEntry(id); }

    /// Return the instruction table entry associated with the given
    /// instruction id. Return illegal instruction entry id is out of
    /// bounds.
    const InstEntry& getInstructionEntry(const std::string& name) const
    { return decoder_.getInstructionEntry(name); }

    /// Return the CS registers associated with this hart.
    const CsRegs<URV>& csRegs() const
    { return csRegs_; }

    /// Return the vector registers associated with this hart.
    const VecRegs& vecRegs() const
    { return vecRegs_; }

    /// Return the virtmem associated with this hart.
    const VirtMem& virtMem() const
    { return virtMem_; }

    /// Return the virtmem associated with this hart.
    VirtMem& virtMem()
    { return virtMem_; }

    /// Clear page table walk trace information.
    void clearPageTableWalk()
    { return virtMem_.clearPageTableWalk(); }

    /// Return the IMSIC associated with this hart.
    std::shared_ptr<TT_IMSIC::Imsic> imsic() const
    { return imsic_; }

    /// Locate the ELF function containing the give address returning true
    /// on success and false on failure.  If successful set name to the
    /// corresponding function name and symbol to the corresponding symbol
    /// value.
    bool findElfFunction(URV addr, std::string& name, ElfSymbol& value) const
    { return memory_.findElfFunction(addr, name, value); }

    /// Set val to the value of the byte at the given address
    /// returning true on success and false if address is out of
    /// bounds. Memory is little-endian. Bypass physical memory
    /// attribute checking if usePma is false.
    bool peekMemory(uint64_t addr, uint8_t& val, bool usePma, bool skipData = false) const;

    /// Half-word version of the preceding method.
    bool peekMemory(uint64_t addr, uint16_t& val, bool usePma, bool skipData = false) const;

    /// Word version of the preceding method.
    bool peekMemory(uint64_t addr, uint32_t& val, bool usePma, bool skipData = false) const;

    /// Double-word version of the preceding method.
    bool peekMemory(uint64_t addr, uint64_t& val, bool usePma, bool skipData = false) const;

    /// Set the memory byte at the given address to the given value.
    /// Return true on success and false on failure (address out of
    /// bounds, location not mapped, location not writable etc...)
    /// Bypass physical memory attribute checking if usePma is false.
    bool pokeMemory(uint64_t addr, uint8_t val, bool usePma,
                    bool skipFetch = false, bool skipData = false, bool skipMem = false);

    /// Half-word version of the preceding method.
    bool pokeMemory(uint64_t addr, uint16_t val, bool usePma,
                    bool skipFetch = false, bool skipData = false, bool skipMem = false);

    /// Word version of the preceding method.
    bool pokeMemory(uint64_t addr, uint32_t val, bool usePma,
                    bool skipFetch = false, bool skipData = false, bool skipMem = false);

    /// Double-word version of the preceding method.
    bool pokeMemory(uint64_t addr, uint64_t val, bool usePma,
                    bool skipFetch = false, bool skipData = false, bool skipMem = false);

    /// Define value of program counter after a reset.
    void defineResetPc(URV addr)
    { resetPc_ = addr; }

    /// Define value of program counter after a non-maskable interrupt.
    void defineNmiPc(URV addr)
    { nmiPc_ = addr; }

    /// Define value of program counter after an exception in non-maskable
    /// interrupt code.
    void defineNmiExceptionPc(URV addr)
    { nmiExceptionPc_ = addr; }

    /// Clear/set pending non-maskable-interrupt.
    void setPendingNmi(URV cause);

    /// Clear all pending non-maskable-interrupts.
    void clearPendingNmi();

    /// Clear given pending non-maskable-interrupt.
    void clearPendingNmi(URV cause);

    /// Set/clear Supervisor external interrupt pin.
    void setSeiPin(bool flag)
    { seiPin_ = flag; csRegs_.setSeiPin(flag); }

    /// Return the current state of the Supervisor external interrupt pin.
    bool getSeiPin() const
    { return seiPin_; }

    /// Set/clear the supervisor external interrupt signal of an APLIC domain in direct
    /// delivery mode. It is ORed into MIP.SEIP and is separate from the software-writable
    /// SEIP bit and from the SEI pin (also driven by the IMSIC).
    void setAplicSei(bool flag)
    { csRegs_.setAplicSei(flag); }

    /// Set/clear the machine-level APLIC interrupt signal (direct delivery mode).
    void setAplicMei(bool flag)
    { csRegs_.setAplicMei(flag); }

    /// Set a low priority exception of type fetch or load to be applied to the next
    /// instruction and to be automatically cleared afterwards. The exception may have no
    /// effect if the next instruction encounters a higher priority exception, is
    /// interrupted, or if it does not match the exception type (for example, if the next
    /// instruction is an add and the injected exception type is load, then there is no
    /// match). This is useful to the test-bench allowing it to inject hardware-error
    /// exceptions into fetch/load transactions. If isLoad is true, the injected exception
    /// is of type load; otherwise, it is of type fetch. A fetch exception applies to all
    /// instructions. A load exception applies to load/amo instructions. The given address
    /// is the address that encountered the hardware error. For a vector load, the element
    /// index is that of the particular element that encountered the error.
    void injectException(bool isLoad, URV cause, unsigned elemIx, URV addr)
    {
      injectExceptionIsLd_ = isLoad;
      injectException_ = static_cast<ExceptionCause>(cause);
      injectExceptionElemIx_ = elemIx;
      injectAddr_ = addr;
    }

    /// Define address to which a write will stop the simulator. An
    /// sb, sh, or sw instruction will stop the simulator if the write
    /// address of the instruction is identical to the given address.
    void setToHostAddress(uint64_t address);

    void setFromHostAddress(uint64_t addr, bool enabled)
    { fromHost_ = addr; fromHostValid_ = enabled; }

    /// Undefine address to which a write will stop the simulator
    void clearToHostAddress();

    /// Set address to the special address writing to which stops the simulation. Return
    /// true on success and false on failure (no such address defined).
    bool getToHostAddress(uint64_t& address) const
    { if (toHostValid_) address = toHost_; return toHostValid_; }

    /// Set address to the HTIF fromhost address. Return true on success and false on
    /// failure (no such address defined).
    bool getFromHostAddress(uint64_t& address) const
    { if (fromHostValid_) address = fromHost_; return fromHostValid_; }

    /// Return true if given address is an HTIF address.
    bool isHtifAddr(uint64_t a) const
    { return (toHostValid_ and a == toHost_) or (fromHostValid_ and a == fromHost_); }

    /// Program counter.
    URV pc() const
    { return pc_; }

    /// Support for tracing: Return the pc of the last executed
    /// instruction.
    URV lastPc() const
    { return currPc_; }

    /// Support for tracing: Return the privilege mode before the last
    /// executed instruction.
    PrivilegeMode lastPrivMode() const
    { return lastPriv_; }

    /// Support for tracing: Return the index of the integer register
    /// written by the last executed instruction. Return -1 if no
    /// integer register was written.
    int lastIntReg() const
    { return intRegs_.getLastWrittenReg(); }

    /// Similar to lastIntReg() but if successful set val to the
    /// previous value of the integer register written by the last
    /// executed instruction.
    int lastIntReg(uint64_t& val) const
    { return intRegs_.getLastWrittenReg(val); }

    /// Support for tracing: Return the index of the floating point
    /// register written by the last executed instruction. Return -1
    /// it no FP register was written.
    int lastFpReg() const
    { return fpRegs_.getLastWrittenReg(); }

    /// Similar to lastFpReg() but if successful set val to the
    /// previous value of the integer register written by the last
    /// executed instruction.
    int lastFpReg(uint64_t& val) const
    { return fpRegs_.getLastWrittenReg(val); }

    /// Support for tracing: Return the incremental change to the FFLAGS
    /// register by the last floating point instruction. Return zer0
    /// if last instruction was not FP or if it had no impact on FFLAGS.
    unsigned lastFpFlags() const
    { return fpRegs_.getLastFpFlags(); }

    /// Support for tracing: Return the index of the destination
    /// vector register of the last executed instruction. Return -1 if
    /// no vector register was written. Set group to the effective
    /// group multiplier.
    int lastVecReg(const DecodedInst& di, unsigned& group) const;

    /// Support for tracing: Return incremental changes to fp flags and vxsat,
    /// but for vector instructions on per-element basis.
    void lastIncVec(std::vector<uint8_t>& fpFlags, std::vector<uint8_t>& vxsat,
                    std::vector<VecRegs::Step>& steps) const
    { return vecRegs_.lastIncVec(fpFlags, vxsat, steps); }

    /// Return true if the last executed instruction triggered a trap
    /// (had an exception or encoutered an interrupt).
    bool lastInstructionTrapped() const
    { return hasException_ or hasInterrupt_; }

    /// Return true if has NMI pending.
    bool hasNmiPending() const
    { return nmiPending_; }

    /// Return true if the last executed instruction did not complete.
    bool lastInstructionCancelled() const
    { return enteredDebugMode_ or hasException_ or hasInterrupt_ or criticalErrorStep_; }

    /// Return true if the last executed instruction was interrupted.
    bool lastInstructionInterrupted() const
    { return hasInterrupt_; }

    /// Return trap number (content of MCAUSE/SCAUSE/VSCAUSE) of last executed
    /// instruction. Valid only if last instruction had a trap: lastInstructionTrapped().
    URV lastTrapCause() const
    { return trapCause_; }

    /// Support for tracing: Fill the csrs vector with the
    /// register-numbers of the CSRs written by the execution of the
    /// last instruction. CSRs modified as a side effect (e.g. mcycle
    /// and minstret) are not included.
    void lastCsr(std::vector<CsrNumber>& csrs) const
    { csRegs_.getLastWrittenRegs(csrs); }

    /// Return the CSR value produced by the last executed instruction.
    URV lastCsrValue(CsrNumber csr)
    { return csRegs_.lastCsrValue(csr); }

    /// Support for tracing: Fill the csrs vector with the
    /// register-numbers of the CSRs written by the execution of the
    /// last instruction. CSRs modified as a side effect (e.g. mcycle
    /// and minstret) are not included. Fill the triggers vector with
    /// the numbers of the debug-trigger registers written by the
    /// execution of the last instruction.
    void lastCsr(std::vector<CsrNumber>& csrs,
		 std::vector<unsigned>& triggers) const;

    /// Support for tracing: Set address and value to the physical
    /// memory location changed by the last instruction and return the
    /// number of bytes written. Return 0 leaving addr and value
    /// unmodified if last instruction did not write memory (not a
    /// store or store got trapped).
    /// Note: For failed SC, this returns 0 since no write occurred.
    unsigned lastStore(uint64_t& addr, uint64_t& value) const
    {
      if (not ldStWrite_)
	return 0;
      addr = ldStPhysAddr1_;
      value = ldStData_;
      return ldStSize_;
    }

    /// Similar to the previous lastStore but for page crossing stores, pa2 will be set to
    /// the physical address of the second page. If store did not cross a page boundary
    /// pa2 will be the same as pa1. Va is the virtual address of the store data.
    /// Note: For failed SC (store-conditional) instructions, this returns the address
    /// even though no write occurred (ldStWrite_ is false), with size indicating
    /// whether SC succeeded (>0) or failed (0 with ldStAtomic_=true).
    unsigned lastStore(uint64_t& va, uint64_t& pa1, uint64_t& pa2, uint64_t& value) const
    {
      // Return address info even for failed SC (ldStWrite_=false but ldStAtomic_=true and ldStSize_>0)
      if (not ldStWrite_ and not (ldStAtomic_ and ldStSize_ > 0))
	return 0;
      va = ldStAddr_;
      pa1 = ldStPhysAddr1_;
      pa2 = ldStPhysAddr2_;
      value = ldStData_;
      return ldStWrite_ ? ldStSize_ : 0;
    }

    /// Set pa/va/low/high to the addresses and data of the last successful amocas_q
    /// instruction returning true on success. Return false if the last executed instruction
    /// was not a successful amocas_q instruction.
    bool lastAmocas_q(uint64_t& va, uint64_t& pa, uint64_t& low, uint64_t& high) const
    {
      if (not ldStWrite_ or ldStSize_ != 16)
        return false;
      va = ldStAddr_;
      pa = ldStPhysAddr1_;
      low = ldStData_;
      high = ldStData2_;
      return true;
    }

    bool lastAmocasSuccessful() const
    { return ldStWrite_ and ldStAtomic_ and ldStSize_ > 0; }

    /// If last executed instruction is a CMO (cache maintenance operation), then set
    /// vaddr/paddr to the corresponding data virtual/physical address returning the
    /// cache line size. Return 0 otherwise leaving vadd/paddr unmodified.
    unsigned lastCmo(uint64_t& vaddr, uint64_t& paddr) const
    {
      if (ldStSize_ != cacheLineSize_)
	return 0;
      vaddr = ldStAddr_;
      paddr = ldStPhysAddr1_;
      return ldStSize_;
    }

    /// Return the cache line size.
    unsigned cacheLineSize() const
    { return cacheLineSize_; }

    /// Return the cache line number (address divided by line-size) of the given address.
    uint64_t cacheLineNum(uint64_t addr) const
    { return addr >> cacheLineShift_; }

    /// Set the cache line size to n which must be a power of 2.
    void setCacheLineSize(unsigned n)
    {
      assert(n > 0);
      assert((n & (n-1)) == 0);
      cacheLineSize_ = n;
      cacheLineShift_ = std::countr_zero(n);
      assert((unsigned(1) << cacheLineShift_) == n);
    }

    /// Align the given address to the closest smaller cache line boundary.
    uint64_t cacheLineAlign(uint64_t addr) const
    { return (addr >> cacheLineShift_) << cacheLineShift_; }

    const VecLdStInfo& getLastVectorMemory() const
    { return vecRegs_.getLastMemory(); }

    /// Computes the base register and registers used of a vector load/store
    /// instruction. This helper trims by vstart/vl (not vm). This is for MCM
    /// dependency tracking.
    bool getLastVecLdStRegsUsed(const DecodedInst& di, unsigned opIx,
                                unsigned& regBase, unsigned& regCount) const;

    /// Return data size if last instruction is a ld/st instruction (AMO is considered a
    /// store) setting virtAddr and physAddr to the corresponding virtual and physical
    /// data addresses. Return 0 if last instruction was not a ld/st instruction
    /// leaving virtAddr and physAddr unmodified. The value of physAddr will be zero
    /// if virtual to physical translation encountered an exception.
    unsigned lastLdStAddress(uint64_t& virtAddr, uint64_t& physAddr) const
    {
      if (ldStSize_ == 0)
	return 0;
      virtAddr = ldStAddr_;
      physAddr = ldStPhysAddr1_;
      return ldStSize_;
    }

    /// Similar to previous lastLdStAddress but also returns in pa2 the address
    /// on the other page for a page crossing store. If store is not page crossing
    /// then pa2 will be the same as pa1.
    unsigned lastLdStAddress(uint64_t& virtAddr, uint64_t& pa1, uint64_t& pa2) const
    {
      if (ldStSize_ == 0)
	return 0;
      virtAddr = ldStAddr_;
      pa1 = ldStPhysAddr1_;
      pa2 = ldStPhysAddr2_;
      return ldStSize_;
    }

    /// Return the size of the last ld/st instruction or 0 if last
    /// instruction was not a ld/st.
    unsigned lastLdStSize() const
    { return ldStSize_; }

    /// Return true if last branch instruction was taken.
    bool lastBranchTaken() const
    { return lastBranchTaken_; }

    /// Return true if last instruction is a ld/st instruction, setting misal
    /// to true if the memory access was misaligned
    bool misalignedLdSt(bool& misal) const
    {
      if (ldStSize_ == 0)
        return false;
      misal = misalignedLdSt_;
      return true;
    }

    /// Read instruction at given virtual address. Return true on success and false if
    /// address does not translate or if physical address is out of bounds. If successful
    /// set paddr to the translated address.
    bool readInst(uint64_t vaddr, uint64_t& paddr, uint32_t& instr);

    /// Similar to above but does not expose physical address.
    bool readInst(uint64_t vaddr, uint32_t& instr);

    /// Read the first halfword of the instruction at the given virtual address, setting
    /// paddr to its physical address. Return false if it does not translate, is not
    /// executable, or is out of bounds. Translation does not update A/D bits.
    bool readInstLow(uint64_t vaddr, uint64_t& paddr, uint16_t& low);

    /// Size in bytes of the instruction at the given virtual address, for comparing
    /// instruction address triggers before the fetch: from its first halfword, or
    /// unreadableInstTrigSize_ when that cannot be read.
    unsigned instSizeForTrigger(uint64_t vaddr);

    /// Set instruction count limit: When running with tracing the run and the runUntil
    /// methods will stop if the retired instruction count (true count and not value of
    /// minstret) reaches or exceeds the limit. If failOnLimit is true, then exit
    /// with a code of 1 when the executed instruction count reaches the given limit;
    /// otherwise, exit with a code of 0.
    void setInstructionCountLimit(uint64_t limit, bool failOnLimit = false)
    {
      instCountLim_ = limit;
      failOnInstLimit_ = failOnLimit;
    }

    /// If flag is true then exist with a fail code (non-zero) when we reach the
    /// instruction count limit; otherwise, exit with a success code (zero).
    void setFailOnInstructionCountLimit(bool flag)
    { failOnInstLimit_ = flag; }

    /// Mark a hart without supervisor/user extensions and without ACLINT/AIA as capable
    /// of receiveing interrupts. This is used by a test-bench that injects interrupts
    /// directly into MIP.
    void setCanReceiveInterrupts(bool flag)
    { canReceiveInterrupts_ = flag; }

    /// Return true if this hart can receive interrupts either because it has an interrupt
    /// controller or it was marked as such with setCanReceiveInterrupts.
    bool canReceiveInterrupts() const
    { return canReceiveInterrupts_ or isRvaia() or hasAclint(); }

    /// Return current instruction count limit.
    uint64_t getInstructionCountLimit() const
    { return instCountLim_; }

    /// Reset executed instruction count.
    void setInstructionCount(uint64_t count)
    { if (hasRoiTraceEnabled()) traceCount_ = count; else execCount_ = count; }

    /// Get executed instruction count.
    uint64_t getInstructionCount() const 
    { return hasRoiTraceEnabled() ? traceCount_ : execCount_; }

    /// Define a memory mapped register. Address must be within an
    /// area already defined using defineMemoryMappedRegisterArea.
    bool defineMemoryMappedRegisterWriteMask(uint64_t addr, uint32_t mask);

    /// Performs similar function to setInstructionCountLimit but operates on retired
    /// instruction.
    void setRetiredInstructionCountLimit(uint64_t limit)
    { retCountLim_ = limit; }

    /// Reset retired instruction count. Trapped instructions are not counted as retired.
    void setRetiredInstructionCount(uint64_t count)
    { retireCount_ = count; }

    /// Get retired instruction count. Trapped instructions are not counted as retired.
    uint64_t getRetiredInstructionCount() const
    { return retireCount_; }

    /// Get the time CSR value.
    uint64_t getTime() const
    { return time_; }

    /// Set the time CSR value. Used by a timing model that drives time from its own clock
    /// (with autoIncrementTimer(false)).
    void setTime(uint64_t t)
    { atomic_ref(time_).store(t, std::memory_order_relaxed); }

    /// Return count of traps (exceptions or interrupts) seen by this
    /// hart.
    uint64_t getTrapCount() const
    { return exceptionCount_ + interruptCount_; }

    /// Return count of exceptions seen by this hart.
    uint64_t getExceptionCount() const
    { return exceptionCount_; }

    /// Return count of interrupts seen by this hart.
    uint64_t getInterruptCount() const
    { return interruptCount_; }

    /// Get the value of ELP.
    bool getElp() const
    { return elp_; }

    /// Set the ELP value.
    void setElp(bool val)
    { elp_ = val; }

    /// Set pre and post to the count of "before"/"after" triggers
    /// that tripped by the last executed instruction.
    void countTrippedTriggers(unsigned& pre, unsigned& post) const
    { csRegs_.countTrippedTriggers(pre, post); }

    /// Set change to the components of the given trigger that were changed by the last
    /// executed instruction. Each entry is a component number (e.g. TDATA1, TINFO, ...)
    /// with the corresponding value.
    void getTriggerChange(URV trigger, std::vector<std::pair<CsrNumber, uint64_t>>& change) const
    { csRegs_.getTriggerChange(trigger, change); }

    /// Enable collection of instruction frequencies.
    void enableInstructionFrequency(bool b);

    /// Enable/disable trapping of arithmetic vector instruction when vstart is non-zero.
    void enableTrapNonZeroVstart(bool flag)
    { trapNonZeroVstart_ = flag; }

    /// Enable/disable trapping on out of bound vstart value (vstart >= VLMAX).
    void enableTrapOobVstart(bool flag)
    { trapOobVstart_ = flag; }

    /// Print to the log file masked off vector load elements if flag is true.
    void logMaskedVecLoad(bool flag)
    { logMaskedVecLoad_ = flag; }

    /// Print to the log file masked off vector store elements if flag is true.
    void logMaskedVecStore(bool flag)
    { logMaskedVecStore_ = flag; }

    /// Enable/disable the c (compressed) extension.
    void enableRvc(bool flag)
    { enableExtension(RvExtension::C, flag); }

    /// Enable/disable the f (floating point) extension.
    void enableRvf(bool flag);

    /// Enable/disable the d (double-precision floating point) extension.
    void enableRvd(bool flag)
    { enableExtension(RvExtension::D, flag); }

    /// Enable/disable the supervisor timer compare extension (sstc).
    void enableRvsstc(bool flag)
    { enableExtension(RvExtension::Sstc, flag); csRegs_.enableSstc(flag); }

    /// Enable/disable counter overflow extension (sscofpmf)
    void enableSscofpmf(bool flag)
    {
      enableExtension(RvExtension::Sscofpmf, flag);
      csRegs_.enableSscofpmf(flag);
    }

    /// Enable/disbale smstateen extension.
    void enableSmstateen(bool flag)
    {
      enableExtension(RvExtension::Smstateen, flag);
      csRegs_.enableSmstateen(flag);
    }

    /// Enable/disbale ssqosid extension.
    void enableSsqosid(bool flag)
    {
      enableExtension(RvExtension::Ssqosid, flag);
      csRegs_.enableSsqosid(flag);
    }

    /// Enable/disable the resumable non maskable interrupt (Smrnmi) extension.
    void enableSmrnmi(bool flag)
    { enableExtension(RvExtension::Smrnmi, flag); csRegs_.enableSmrnmi(flag); }

    /// Enable/disable Smdbltrp (double-trap) extension.
    void enableSmdbltrp(bool flag)
    { enableExtension(RvExtension::Smdbltrp, flag); csRegs_.enableSmdbltrp(flag); }

    /// Enable/disable Ssdbltrp (S-mode double-trap) extension.
    void enableSsdbltrp(bool flag)
    { enableExtension(RvExtension::Ssdbltrp, flag); csRegs_.enableSsdbltrp(flag); }

    /// Enable/disable Smip (machine interrupt push/pop context save) extension.
    /// The mipu enable now lives in miconfig (Smnip), not mstatus, so there is
    /// no mstatus bit to gate here.
    void enableSmip(bool flag)
    { enableExtension(RvExtension::Smip, flag); }

    /// Enable/disable Ssip (supervisor interrupt push/pop context save) extension.
    /// The sipu enable now lives in miconfig/siconfig (Ssnip), not mstatus.
    void enableSsip(bool flag)
    { enableExtension(RvExtension::Ssip, flag); }

    /// Enable/disable smmpm extension.
    void enableSmmpm(bool flag)
    { enableExtension(RvExtension::Smmpm, flag); csRegs_.enableSmmpm(flag); }

    /// Enable/disable ssnpm extension.
    void enableSsnpm(bool flag)
    { enableExtension(RvExtension::Ssnpm, flag); csRegs_.enableSsnpm(flag); }

    /// Enable/disable smnpm extension.
    void enableSmnpm(bool flag)
    { enableExtension(RvExtension::Smnpm, flag); csRegs_.enableSmnpm(flag); }

    /// Enable/disable Zicntr extension.
    void enableZicntr(bool flag)
    {
      enablePerformanceCounters(flag);
      enableExtension(RvExtension::Zicntr, flag);
      csRegs_.enableZicntr(flag);
    }

    /// Enable/disable Zihpm extension.
    void enableZihpm(bool flag)
    { enableExtension(RvExtension::Zihpm, flag); csRegs_.enableZihpm(flag); }

    /// Enable/disable zkr extension.
    void enableZkr(bool flag)
    { enableExtension(RvExtension::Zkr, flag); csRegs_.enableZkr(flag); }

    /// Enable/disable the Smepmp extension.
    void enableSmepmp(bool flag)
    { csRegs_.enableSmepmp(flag); }

    /// Enable/disable Zicfilp extension.
    void enableZicfilp(bool flag)
    { enableExtension(RvExtension::Zicfilp, flag); csRegs_.enableZicfilp(flag); }

    /// Enable/disable Zicfiss extension.
    void enableZicfiss(bool flag)
    {
      enableExtension(RvExtension::Zicfiss, flag);
      csRegs_.enableZicfiss(flag);
      shadowStackOn_ = flag;
    }

    /// Enable/disable Smcsps extension.
    void enableSmcsps(bool flag)
    { enableExtension(RvExtension::Smcsps, flag); csRegs_.enableSmcsps(flag); }

    /// Enable/disable Sscsps extension.
    void enableSscsps(bool flag)
    { enableExtension(RvExtension::Sscsps, flag); csRegs_.enableSscsps(flag); }

    /// Enable/disable Smnip extension (nested machine interrupt preemption).
    void enableSmnip(bool flag)
    { enableExtension(RvExtension::Smnip, flag); csRegs_.enableSmnip(flag); }

    /// Enable/disable Ssnip extension (nested supervisor interrupt preemption).
    void enableSsnip(bool flag)
    { enableExtension(RvExtension::Ssnip, flag); csRegs_.enableSsnip(flag); }

    /// Enable/disable Smijt extension (interrupt jump table at machine level).
    void enableSmijt(bool flag)
    { enableExtension(RvExtension::Smijt, flag); csRegs_.enableSmijt(flag); }

    /// Enable/disable Ssijt extension (interrupt jump table at supervisor level).
    void enableSsijt(bool flag)
    { enableExtension(RvExtension::Ssijt, flag); csRegs_.enableSsijt(flag); }

    /// Put this hart in debug mode setting the DCSR cause field to
    /// the given cause. Set the debug pc (DPC) to the given pc.
    void enterDebugMode_(DebugModeCause cause, URV pc);

    /// Put this hart in debug mode setting the DCSR cause field to
    /// either DEBUGGER or SETP depending on the step bit of DCSR.
    /// Set the debug pc (DPC) to the given pc.
    void enterDebugMode(URV pc);

    /// True if in debug mode.
    bool inDebugMode() const
    { return debugMode_; }

    /// True if DCSR.step is on.
    bool hasDcsrStep() const
    { return dcsrStep_; }

    /// Enter debug mode if dcsr step unless already there. The instruction that resumes
    /// from debug mode (dret, executed in debug mode) is not the stepped instruction, and
    /// a hart in the critical-error state executes none.
    void evaluateDebugStep()
    {
      if (dcsrStep_ and not debugMode_ and not lastDm_ and not ebreakInstDebug_ and
          not criticalError_)
        enterDebugMode_(DebugModeCause::STEP, pc_);
    }

    /// Take this hart out of debug mode.
    void exitDebugMode();

    /// Print collected instruction frequency to the given file.
    void reportInstructionFrequency(FILE* file) const;

    /// Print collected trap stats to the given file.
    void reportTrapStat(FILE* file) const;

    /// Print collected load-reserve/store-conditional stats on the given file.
    void reportLrScStat(FILE* file) const;

    /// Reset trace data (items changed by the execution of an
    /// instruction.)
    void clearTraceData();

    /// Enable debug-triggers. Without this, triggers will not trip and will not cause
    /// exceptions.
    void enableSdtrig(bool flag)
    {
      sdtrigOn_ = flag;
      csRegs_.enableSdtrig(flag);
      updateCachedTriggerState();
    }

    /// Implement mscontext as an alias of scontext (debug spec 5.7.10).
    void enableMscontext(bool flag)
    { csRegs_.enableMscontext(flag); }

    /// Enable the smcntrpmf (priv mode filetering for MCYCLE/MINSTRET) extension.
    void enableSmcntrpmf(bool flag)
    { csRegs_.enableSmcntrpmf(flag); }

    /// Enable the smcdeleg (delegate counter) extension.
    void enableSmcdeleg(bool flag)
    { csRegs_.enableSmcdeleg(flag); }

    /// Enable the sscsrind (indirect CSR) extension.
    void enableSscsrind(bool flag)
    { csRegs_.enableSscsrind(flag); }

    /// Enable the sscsrind (indirect CSR) extension.
    void enableSmcsrind(bool flag)
    { csRegs_.enableSmcsrind(flag); }

    /// Enable/disable the Smctr extension (Control Transfer Records, M-level).
    void enableSmctr(bool flag)
    { enableExtension(RvExtension::Smctr, flag); csRegs_.enableSmctr(flag); }

    /// Enable/disable the Ssctr extension (Control Transfer Records, S-level).
    void enableSsctr(bool flag)
    { enableExtension(RvExtension::Ssctr, flag); csRegs_.enableSsctr(flag); }

    /// Enable performance counters (count up for some enabled performance counters when
    /// their events do occur).
    void enablePerformanceCounters(bool flag)
    { enableCounters_ = flag;  }

    /// Enable gdb-mode.
    void enableGdb(bool flag)
    { enableGdb_ = flag; }

    /// Open TCP socket for gdb
    bool openTcpForGdb();

    /// Accept a new GDB TCP connection, closing any existing client connection.
    /// Returns the new file descriptor, or -1 if not in TCP mode or on error.
    int acceptGdbConnection();

    /// Set TCP port for gdb
    void setGdbTcpPort(int port)
    { gdbTcpPort_ = port; }

    /// Enable use of ABI register names (e.g. sp instead of x2) in
    /// instruction disassembly.
    void enableAbiNames(bool flag)
    { disas_.enableAbiNames(flag); }

    /// Return true if ABI register names are enabled.
    bool abiNames() const
    { return disas_.abiNames(); }

    /// Enable emulation of newlib system calls.
    void enableNewlib(bool flag)
    { newlib_ = flag; }

    /// Enable emulation of Linux system calls.
    void enableLinux(bool flag)
    { linux_ = flag; syscall_.enableLinux(flag); }

    /// For Linux emulation: Set initial target program break to the
    /// RISCV page address larger than or equal to the given address.
    void setTargetProgramBreak(URV addr);

    /// For Linux emulation: Put the program arguments and user-specified
    /// environment variables on the stack suitable for calling the
    /// target program main from _start. Return true on success and
    /// false on failure (not all stack area required is writable).
    bool setTargetProgramArgs(const std::vector<std::string>& args,
                              const std::vector<std::string>& envVars);

    /// Return physical memory attribute region of a given address.
    Pma getPma(uint64_t addr) const
    { return pmaMgr_.getPma(addr); }

    /// Similar to above but performs an "access".
    Pma accessPma(uint64_t addr) const
    { return pmaMgr_.accessPma(addr); }

    /// Set memory protection access reason.
    void setMemProtAccIsFetch(bool fetch)
    {
      using PAC = PmpManager::AccessReason;
      pmpMgr_.setAccReason(fetch? PAC::Fetch : PAC::LdSt);

      using AAC = PmaManager::AccessReason;
      pmaMgr_.setAccReason(fetch? AAC::Fetch : AAC::LdSt);

      virtMem_.setAccReason(fetch);
    }

    /// Return true if given extension is statically enabled (enabled my
    /// --isa but may be turned off by the MSTATUS/MISA CSRs).
    bool hasIsaExtension(RvExtension ext) const
    { return isa_.isEnabled(ext); }

    /// Return true if rv32f (single precision floating point)
    /// extension is enabled in this hart.
    bool isRvf() const
    { return extensionIsEnabled(RvExtension::F); }

    /// Return true if the half-precision floating point extension is
    /// enabled.
    bool isRvzfh() const
    { return extensionIsEnabled(RvExtension::Zfh); }

    /// Return true if the minimal half-precision floating point
    /// extension is enabled.
    bool isRvzfhmin() const
    { return extensionIsEnabled(RvExtension::Zfhmin); }

    /// Return true if the scalar BF16 converts extension is enabled.
    bool isRvzfbfmin() const
    { return extensionIsEnabled(RvExtension::Zfbfmin); }

    /// Return true if rv64d (double precision floating point)
    /// extension is enabled in this hart.
    bool isRvd() const
    { return extensionIsEnabled(RvExtension::D); }

    /// Return true if the zknd extension (crypto nist decryption) is enabled.
    bool isRvzknd() const
    { return extensionIsEnabled(RvExtension::Zknd); }

    /// Return true if the zkne extension (crypto nist encryption) is enabled.
    bool isRvzkne() const
    { return extensionIsEnabled(RvExtension::Zkne); }

    /// Return true if the zksed extension (crypto sm4 block cipher) is enabled.
    bool isRvzksed() const
    { return extensionIsEnabled(RvExtension::Zksed); }

    /// Return true if the zksh extension (crypto sm3 block hash) is enabled.
    bool isRvzksh() const
    { return extensionIsEnabled(RvExtension::Zksh); }

    /// Return true if the zknh extension (crypto nist hash) is enabled.
    bool isRvzknh() const
    { return extensionIsEnabled(RvExtension::Zknh); }

    /// Return true if the zbkb extension (crypto bit manip) is enabled.
    bool isRvzbkb() const
    { return extensionIsEnabled(RvExtension::Zbkb); }

    /// Return true if the zbkc extension (crypto carryless multiplication) is enabled.
    bool isRvzbkc() const
    { return extensionIsEnabled(RvExtension::Zbkc); }

    /// Return true if the zbkx extension (crypto bit manip) is enabled.
    bool isRvzbkx() const
    { return extensionIsEnabled(RvExtension::Zbkx); }

    /// Return true if the svinval extension (TLB invalidate) is enabled.
    bool isRvsvinval() const
    { return extensionIsEnabled(RvExtension::Svinval); }

    /// Return true if the svnapot extension (translation with naturally aligned power of
    /// 2 size larger pages) is enabled.
    bool isRvsvnapot() const
    { return extensionIsEnabled(RvExtension::Svnapot); }

    /// Return true if the zicbom extension (cache block management) is enabled.
    bool isRvzicbom() const
    { return extensionIsEnabled(RvExtension::Zicbom); }

    /// Return true if the zicboz extension (cache block zero) is enabled.
    bool isRvzicboz() const
    { return extensionIsEnabled(RvExtension::Zicboz); }

    /// Return true if the zicbop extension (cache block prefetch) is enabled.
    bool isRvzicbop() const
    { return extensionIsEnabled(RvExtension::Zicbop); }

    /// Return true if the zawrs extension (wait reservation store) is enabled.
    bool isRvzawrs() const
    { return extensionIsEnabled(RvExtension::Zawrs); }

    /// Return true if the smctr extension (Control Transfer Records, M-level) is enabled.
    bool isRvsmctr() const
    { return extensionIsEnabled(RvExtension::Smctr); }

    /// Return true if the ssctr extension (Control Transfer Records, S-level) is enabled.
    bool isRvssctr() const
    { return extensionIsEnabled(RvExtension::Ssctr); }

    /// Return true if CTR (Smctr/Ssctr) state is currently accessible given mstateen0.CTR/
    /// hstateen0.CTR, by reusing the existing per-CSR isStateEnabled plumbing with SCTRSTATUS
    /// as a stand-in CTR-tagged CSR number (chosen arbitrarily; any of SCTRCTL/SCTRDEPTH/
    /// SCTRSTATUS/VSCTRCTL would give the identical answer since they all require the same
    /// rseb.bits_.CTR bit). Used by SCTRCLR's own illegal/virtual-instruction gate
    /// (execSctrclr, ctr.cpp). CTR's own recording-qualification path (ctrQualifies et al.)
    /// deliberately does NOT call this helper -- implicit background recording is not
    /// gated by mstateen0/hstateen0.CTR at all, only explicit SCTRCLR/CSR access is.
    bool ctrStateEnabled() const
    { return csRegs_.isStateEnabled(CsrNumber::SCTRSTATUS, privilegeMode(), virtMode()); }

    /// Return true if the zmmul extension (multiply) is enabled.
    bool isRvzmmul() const
    { return extensionIsEnabled(RvExtension::Zmmul); }

    /// Return true if the E (embedded) extension is enabled in this hart.
    bool isRve() const
    { return extensionIsEnabled(RvExtension::E); }

    /// Return true if rv64 (64-bit option) extension is enabled in
    /// this hart.
    static constexpr bool isRv64()
    { return rv64_; }

    /// Return true if the M (multiply + divide) extension is enabled in this hart.
    bool isRvm() const
    { return extensionIsEnabled(RvExtension::M); }

    /// Return true if the C (compression) extension is enabled in this hart.
    bool isRvc() const
    { return extensionIsEnabled(RvExtension::C); }

    /// Return true if A (atomic + lr/sc) extension is enabled in this hart.
    bool isRva() const
    { return extensionIsEnabled(RvExtension::A); }

    /// Return true if the Zaamo (AMO instrcution subset of A) extension is enabled in
    /// this hart.
    bool isRvZaamo() const
    { return extensionIsEnabled(RvExtension::Zaamo); }

    /// Return true if the Zalrsc (lr/sc subset of A) extension is enabled in this hart.
    bool isRvZalrsc() const
    { return extensionIsEnabled(RvExtension::Zalrsc); }

    /// Return true if the B (bit-manip) extension is enabled in this hart.
    bool isRvb() const
    { return extensionIsEnabled(RvExtension::B); }

    /// Return true if the S (supervisor-mode) extension is enabled in this hart.
    bool isRvs() const
    { return extensionIsEnabled(RvExtension::S); }

    /// Return true if the H (hypervisor) extension is enabled in this hart.
    bool isRvh() const
    { return extensionIsEnabled(RvExtension::H); }

    /// Return true if the U (user-mode) extension is enabled in this hart.
    bool isRvu() const
    { return extensionIsEnabled(RvExtension::U); }

    /// Return true if the V (vector) extension is present in this hart. The
    /// extension may be currently disabled based on MSTATUS.VS, this has no
    /// impact on the returned value.
    bool isRvv() const
    { return extensionIsEnabled(RvExtension::V); }

    /// Return true if any of the Zve subsets of V (vector) extension is present in this
    /// hart. This include: Zve32x, Zve32f, Zve64x, Zve64f, and Zve64d.
    bool isRvzve() const
    { return isZve_; }

    /// Return true if V or any of its Zve subextensions are present in this hart.  The
    /// V/Zve extensions may be currently disabled based on MSTATUS.VS, this has no impact
    /// on the returned value.
    bool isRvvOrRvzve() const
    { return isRvv() or isRvzve(); }

    /// Return true if zba extension (addrss generation subset of B) is enabled in this
    /// hart.
    bool isRvzba() const
    { return isRvb() or extensionIsEnabled(RvExtension::Zba); }

    /// Return true if zbb extension (basic bit manip subset of B) is enabled in this
    /// hart.
    bool isRvzbb() const
    { return isRvb() or extensionIsEnabled(RvExtension::Zbb); }

    /// Return true if zbc extension (carryless multiply subset of B) is enabled in this
    /// hart.
    bool isRvzbc() const
    { return extensionIsEnabled(RvExtension::Zbc); }

    /// Return true if zbs extension (single bit instructions subset of B) is enabled in
    /// this hart.
    bool isRvzbs() const
    { return isRvb() or extensionIsEnabled(RvExtension::Zbs); }

    /// Return true if the half-precision vector floating point extension is enabled.
    bool isRvzvfh() const
    { return extensionIsEnabled(RvExtension::Zvfh); }

    /// Return true if the minimal half-precision vector floating point extension is
    /// enabled.
    bool isRvzvfhmin() const
    { return extensionIsEnabled(RvExtension::Zvfhmin); }

    /// Return true if the vector bfloat conversions extension is enabled.
    bool isRvzvfbfmin() const
    { return extensionIsEnabled(RvExtension::Zvfbfmin); }

    /// Return true if the vector BF16 widening mul-add extension extension is enabled.
    bool isRvzvfbfwma() const
    { return extensionIsEnabled(RvExtension::Zvfbfwma); }

    /// Return true if the supervisor timer compare extension is enabled.
    bool isRvsstc() const
    { return extensionIsEnabled(RvExtension::Sstc); }

    /// Return true if the bit-manip vector extension zvbb is enabled.
    bool isRvzvbb() const
    { return extensionIsEnabled(RvExtension::Zvbb); }

    /// Return true if the bit-manip vector extension zvbc is enabled.
    bool isRvzvbc() const
    { return extensionIsEnabled(RvExtension::Zvbc); }

    /// Return true if the zvkg (vector Galois hash) extension is enabled.
    bool isRvzvkg() const
    { return extensionIsEnabled(RvExtension::Zvkg); }

    /// Return true if the zvkned (vector AES block cypher) extension is enabled.
    bool isRvzvkned() const
    { return extensionIsEnabled(RvExtension::Zvkned); }

    /// Return true if the vector secure hash zvknha extension is enabled.
    bool isRvzvknha() const
    { return extensionIsEnabled(RvExtension::Zvknha); }

    /// Return true if the vector secure hash zvknhb extension is enabled.
    bool isRvzvknhb() const
    { return extensionIsEnabled(RvExtension::Zvknhb); }

    /// Return true if the vector ShangMi SM4 extension is enabled.
    bool isRvzvksed() const
    { return extensionIsEnabled(RvExtension::Zvksed); }

    /// Return true if the vector ShanMi SM43 extension is enabled.
    bool isRvzvksh() const
    { return extensionIsEnabled(RvExtension::Zvksh); }

    /// Return true if the vector Zvkb extension (vector crypto bit manip) is enabled.
    bool isRvzvkb() const
    { return extensionIsEnabled(RvExtension::Zvkb); }

    /// Return true if the zvzip extension (vector zip) is enabled.
    bool isRvzvzip() const
    { return extensionIsEnabled(RvExtension::Zvzip); }

    /// Return true if the Zvabd extension (absolute difference) is enabled.
    bool isRvzvabd() const
    { return extensionIsEnabled(RvExtension::Zvabd); }

    /// Return true if the Smdbltrp extension (double trap) is enabled.
    bool isRvsmdbltrp() const
    { return extensionIsEnabled(RvExtension::Smdbltrp); }

    /// Return true if the Ssdbltrp extension (S-mode double trap) is enabled.
    bool isRvssdbltrp() const
    { return extensionIsEnabled(RvExtension::Ssdbltrp); }

    /// Return true if the Smrnmi extension (non-maskable-interrupts) is enabled.
    bool isRvsmrnmi() const
    { return extensionIsEnabled(RvExtension::Smrnmi); }

    /// Return true if the zicond extension (conditional operations) is enabled.
    bool isRvzicond() const
    { return extensionIsEnabled(RvExtension::Zicond); }

    /// Return true if the Smcsps extension (M conditional stack pointer) is enabled.
    bool isRvsmcsps() const
    { return extensionIsEnabled(RvExtension::Smcsps); }

    /// Return true if the Sscsps extension (S conditional stack pointer) is enabled.
    bool isRvsscsps() const
    { return extensionIsEnabled(RvExtension::Sscsps); }

    /// Return true if the zca (integer subset of C) extension is enabled.
    bool isRvzca() const
    { return extensionIsEnabled(RvExtension::Zca); }

    /// Return true if the Smip extension is enabled.
    bool isRvsmip() const
    { return extensionIsEnabled(RvExtension::Smip); }

    /// Return true if the Smip extension is enabled.
    bool isRvssip() const
    { return extensionIsEnabled(RvExtension::Ssip); }

    /// Return true if the zcb (simple comprssed) extension is enabled.
    bool isRvzcb() const
    { return extensionIsEnabled(RvExtension::Zcb); }

    /// Return true if the zcd (compressed double presicion ld/st) extension is enabled.
    bool isRvzcd() const
    { return extensionIsEnabled(RvExtension::Zcd); }

    /// Return true if the zcf (compressed single precision ld/st) extension is enabled.
    bool isRvzcf() const
    { return extensionIsEnabled(RvExtension::Zcf); }

    /// Return true if the zfa (additional floating point) extension is enabled.
    bool isRvzfa() const
    { return extensionIsEnabled(RvExtension::Zfa); }

    /// Return true if the advanced interrupt architecture extension is enabled.
    bool isRvaia() const
    { return extensionIsEnabled(RvExtension::Smaia); }

    /// Return true if the Zacas extension (compare and swap) is enabled.
    bool isRvzacas() const
    { return extensionIsEnabled(RvExtension::Zacas); }

    /// Return true if the maybe-op extenstion is enabled.
    bool isRvzimop() const
    { return extensionIsEnabled(RvExtension::Zimop); }

    /// Return true if the compressed maybe-op extenstion is enabled.
    bool isRvzcmop() const
    { return extensionIsEnabled(RvExtension::Zcmop); }

    /// Return true if Smmpm extension (control pointer maksing in M mode) is enabled.
    bool isRvSmmpm() const
    { return extensionIsEnabled(RvExtension::Smmpm); }

    /// Return true if Ssnpm extension (control pointer maksing in U/VU mode) is enabled.
    bool isRvSsnpm() const
    { return extensionIsEnabled(RvExtension::Ssnpm); }

    /// Return true if Ssnpm extension (control pointer maksing in S/HS mode) is enabled.
    bool isRvSmnpm() const
    { return extensionIsEnabled(RvExtension::Smnpm); }

    /// Return true if Zicfilp extension (landing pad) is enabled.
    bool isRvZicfilp() const
    { return extensionIsEnabled(RvExtension::Zicfilp); }

    /// Return true if Zicfiss extension (shadow stack) is enabled.
    bool isRvZicfiss() const
    { return shadowStackOn_; }

    /// Enabled/disable Zibi extension (branch with immidiate).
    void enableZibi(bool flag)
    { enableExtension(RvExtension::Zibi, flag); }

    /// Return true if the Zibi extension (branch with immediate) is enabled.
    bool isRvzibi() const
    { return extensionIsEnabled(RvExtension::Zibi); }

    /// Return true if the Zabha extension (byte/halfword atomics) is enabled.
    bool isRvZabha() const
    { return extensionIsEnabled(RvExtension::Zabha); }

    /// Return true if the Zalasr extension (load-acquire, store-release) is enabled.
    bool isRvZalasr() const
    { return extensionIsEnabled(RvExtension::Zalasr); }

    /// Return true if the Ztso extension (total store ordering) is enabled.
    bool isRvztso() const
    { return extensionIsEnabled(RvExtension::Ztso); }

    /// Return true if the Zilx extension (indexed integer loads) is enabled.
    bool isRvZilx() const
    { return extensionIsEnabled(RvExtension::Zilx); }

    /// Return true if the Zilsd extension (load store double in rv32) is enabled.
    bool isRvzilsd() const
    { return extensionIsEnabled(RvExtension::Zilsd); }

    /// Return true if the Zilsd extension (comparssed load store double in rv32) is
    /// enabled.
    bool isRvzclsd() const
    { return extensionIsEnabled(RvExtension::Zclsd); }

    /// Return true if the Zvfbfa extension (BFloat16 vector) is enabled.
    bool isRvzvfbfa() const
    { return extensionIsEnabled(RvExtension::Zvfbfa); }

    /// Return true if the Zvfopfp8min extension (vector OPFP8 conversion) is enabled.
    bool isRvzvfofp8min() const
    { return extensionIsEnabled(RvExtension::Zvfofp8min); }

    /// Return true if the Zvfwbdota16bf extension (BF16 batched dot-product) is enabled.
    bool isRvzvfwbdota16bf() const
    { return extensionIsEnabled(RvExtension::Zvfwbdota16bf); }

    /// Return true if the Zvfwdota16bf extension (BF16 dot-product) is enabled.
    bool isRvzvfwdota16bf() const
    { return extensionIsEnabled(RvExtension::Zvfwdota16bf); }

    /// Return true if the Zvfqwbdota8f extension (FP8 batched dot-product) is enabled.
    bool isRvzvfqwbdota8f() const
    { return extensionIsEnabled(RvExtension::Zvfqwbdota8f); }

    /// Return true if the Zvqwbdota8i extension (8-bit int batched dot-product) is enabled.
    bool isRvzvqwbdota8i() const
    { return extensionIsEnabled(RvExtension::Zvqwbdota8i); }

    /// Return true if the Zvqwbdota16i extension (16-bit int batched dot-product) is enabled.
    bool isRvzvqwbdota16i() const
    { return extensionIsEnabled(RvExtension::Zvqwbdota16i); }
    /// Return true if the Zvfqwdota8f extension (FP8 dot-product) is enabled.
    bool isRvzvfqwdota8f() const
    { return extensionIsEnabled(RvExtension::Zvfqwdota8f); }

    bool isRvSmijt() const
    { return extensionIsEnabled(RvExtension::Smijt); }

    bool isRvSsijt() const
    { return extensionIsEnabled(RvExtension::Ssijt); }

    bool isRvSmehv() const
    { return extensionIsEnabled(RvExtension::Smehv); }

    bool isRvSsehv() const
    { return extensionIsEnabled(RvExtension::Ssehv); }

    /// Return true if the Zvtbase extension is enabled.
    bool isRvzvtbase() const
    { return extensionIsEnabled(RvExtension::Zvtbase); }

    /// Return true if the Zvt8e extension (TEW=8 tile moves, loads, and stores) is enabled.
    bool isRvzvt8e() const
    { return extensionIsEnabled(RvExtension::Zvt8e); }

    /// Return true if the Zvt16e extension (TEW=16 tile moves, loads, and stores) is enabled.
    bool isRvzvt16e() const
    { return extensionIsEnabled(RvExtension::Zvt16e); }

    /// Return true if the Zvt64e extension (TEW=64 tile moves, loads, and stores) is enabled.
    bool isRvzvt64e() const
    { return extensionIsEnabled(RvExtension::Zvt64e); }

    /// Return true if the Zvti8i32mm extension (Zvt int8 matrix multiply with int32
    /// accumulators) is enabled.
    bool isRvzvti8i32mm() const
    { return extensionIsEnabled(RvExtension::Zvti8i32mm); }

    /// Return true if the Zvtofp8fmm extension (Zvt OCP FP8 matrix multiply with FP32 accumulators) is enabled.
    bool isRvzvtofp8fmm() const
    { return extensionIsEnabled(RvExtension::Zvtofp8fmm); }

    /// Return true if the Zvtfp16fmm extension (Zvt FP16 matrix multiply with FP32 accumulators) is enabled.
    bool isRvzvtfp16fmm() const
    { return extensionIsEnabled(RvExtension::Zvtfp16fmm); }

    /// Return true if the Zvtbf16fmm extension (Zvt BF16 matrix multiply with FP32 accumulators) is enabled.
    bool isRvzvtbf16fmm() const
    { return extensionIsEnabled(RvExtension::Zvtbf16fmm); }

    /// Return true if the Zvtfmm extension (Zvt FP32 matrix multiply with FP32 accumulators) is enabled.
    bool isRvzvtfmm() const
    { return extensionIsEnabled(RvExtension::Zvtfmm); }

    /// Return true if the Zvtdmm extension (Zvt FP64 matrix multiply with FP64 accumulators) is enabled.
    bool isRvzvtdmm() const
    { return extensionIsEnabled(RvExtension::Zvtdmm); }

    /// Return true if current program is considered finished (either
    /// reached stop address or executed exit limit).
    bool hasTargetProgramFinished() const
    { return targetProgFinished_; }

    /// Mark target program as finished/non-finished based on flag.
    void setTargetProgramFinished(bool flag)
    { targetProgFinished_ = flag; }

    /// Make atomic memory operations illegal/legal for non cacheable
    /// memory based on the value of flag (true/false).
    void setAmoInCacheableOnly(bool flag)
    { amoInCacheableOnly_ = flag; }

    uint64_t getMemorySize() const
    { return memory_.size(); }

    /// Return the index of this hart within the system. Harts are
    /// assigned indices 0 to m*n - 1 where m is the number of cores
    /// and n is the number of harts per core.
    unsigned sysHartIndex() const
    { return hartIx_; }

    /// Return the value of the MHARTID CSR.
    URV hartId() const
    { return peekCsr(CsrNumber::MHARTID); }

    /// Record given CSR number for later reporting of CSRs modified by
    /// an instruction.
    void recordCsrWrite(CsrNumber csr)
    { csRegs_.recordWrite(csr); }

    /// Enable/disable performance counters.
    void setPerformanceCounterControl(uint32_t control)
    {
      prevPerfControl_ = perfControl_;
      perfControl_ = control;
    }

    /// Redirect the given output file descriptor (typically that of
    /// stdout or stderr) to the given file. Return true on success
    /// and false on failure.
    bool redirectOutputDescriptor(int fd, const std::string& file);

    /// Redirect the given input file descriptor (typically that of
    /// stdin) to the given file. Return true on success and false on
    /// failure.
    bool redirectInputDescriptor(int fd, const std::string& file);

    /// Rollback destination register of most recent dev/rem
    /// instruction.  Return true on success and false on failure (no
    /// unrolled div/rem inst). This is for the test-bench.
    bool cancelLastDiv();

    /// Make a reservation (for a load-reserve instruction) for this hart and for the the
    /// given address and size.
    void makeLr(uint64_t addr, unsigned size)
    { memory_.makeLr(hartIx_, addr, size); }

    /// Return true if this hart has a reservation (made by a load-reserve instruction)
    /// setting addr/size to the parameters of that reservation. Return false otherwise
    /// leaving addr/size unmodified.
    bool getLr(uint64_t& addr, unsigned& size) const
    { return memory_.getLr(hartIx_, addr, size); }

    /// Returns true if this hart has a valid LR reservation.
    bool hasLr() const
    { return memory_.hasLr(hartIx_); }

    /// Returns true if this hart has valid LR reservation that contains the address range
    /// addr to addr + size - 1 inclusive.
    bool hasLr(uint64_t addr, unsigned size) const
    { return memory_.hasLr(hartIx_, addr, size); }

    /// Cancel load reservation held by this hart (if any). Mark
    /// cause of cancellation which persists until overwritten
    /// by another cancelLr or until a new reservation is made.
    void cancelLr(CancelLrCause cause)
    { memory_.invalidateLr(hartIx_, cause); }

    /// Return the cause of the last LR reservation cancellation.
    CancelLrCause cancelLrCause() const
    { return memory_.cancelLrCause(hartIx_); }

    /// Cancel load reservations in all other harts.
    void cancelOtherHartsLr(uint64_t physAddr)
    {
      uint64_t lineAddr = physAddr - (physAddr % lrResSize_);
      memory_.invalidateOtherHartLr(hartIx_, lineAddr, lrResSize_);
    }

    /// Report the files opened by the target RISCV program during
    /// current run.
    void reportOpenedFiles(std::ostream& out)
    { syscall_.reportOpenedFiles(out); }

    /// Enable forcing a timer interrupt every n instructions.
    /// Nothing is forced if n is zero.
    void setupPeriodicTimerInterrupts(uint64_t n)
    {
      alarmInterval_ = n;
      alarmLimit_ = n? execCount_ + alarmInterval_ : ~uint64_t(0);
      markTimerStale();
    }

    /// Return the memory page size (e.g. 4096).
    uint64_t pageSize() const
    { return memory_.pageSize(); }

    /// Set the physical memory protection grain size (which must
    /// be a power of 2 greater than or equal to 4).
    bool configMemoryProtectionGrain(uint64_t size);

    /// Set the max number of guest external interrupts.
    bool configGuestInterruptCount(unsigned n);

    /// Return the guest interrupt count (GEILEN).
    unsigned guestInterruptCount() const
    { return csRegs_.guestInterruptCount(); }

    /// Set the implementation-specific, bounded time limit for WFI (priv spec
    /// mstatus.TW / hstatus.VTW / U-mode). WFI waits up to this many ticks for
    /// an interrupt. If the bound expires (zero means no wait), WFI traps when
    /// the spec requires a timeout.
    void setWfiTimeout(uint64_t t)
    { wfiTimeout_ = t; }

    /// When false (default), a WFI whose stall bound expires retires
    /// instead of taking an illegal-instruction or virtual-instruction
    /// exception. Does not apply to VU-mode with TW=0, which always traps.
    void setWfiStallException(bool flag)
    { wfiStallException_ = flag; }

    /// Enable user mode.
    void enableUserMode(bool flag)
    { enableExtension(RvExtension::U, flag); csRegs_.enableUserMode(flag); }

    /// Enable supervisor mode.
    void enableSupervisorMode(bool flag)
    { enableExtension(RvExtension::S, flag); csRegs_.enableSupervisorMode(flag); }

    /// Enable hypervisor mode.
    void enableHypervisorMode(bool flag)
    { enableExtension(RvExtension::H, flag); csRegs_.enableHypervisorMode(flag); }

    /// Enable/disable the vector extension or its sub-extensions according to
    /// the ISA string and the MISA.V bit.
    void processVectorExtensions(bool verbose = false);

    /// Enable Advance Interrupt Architecture (AIA) extension.
    void enableAiaExtension(bool flag)
    { isa_.enable(RvExtension::Smaia, flag); enableExtension(RvExtension::Smaia, flag); csRegs_.enableAia(flag); }

    /// Make hfence.gvma ignore guest physical addresses (over-invalidate) when flag is
    /// true.
    void hfenceGvmaIgnoresGpa(bool flag)
    { hfenceGvmaIgnoresGpa_ = flag; }

    /// Clear MTVAL on illegal instruction exception if flag is true.
    /// Otherwise, set MTVAL to the opcode of the illegal instruction.
    void enableClearMtvalOnIllInst(bool flag)
    { clearMtvalOnIllInst_ = flag; }

    /// When flag is true, access to an *ireg* CSR (mireg/sireg/vsireg, including
    /// windows 2-6) while the corresponding *iselect* contains an unimplemented or
    /// out-of-bounds index is a no-op: reads yield zero and writes are ignored.
    /// When false (default), such accesses raise an illegal (or virtual) instruction
    /// exception as recommended by the spec.
    void enableNopIregOnOobIselect(bool flag)
    { csRegs_.enableNopIregOnOobIselect(flag); }

    /// Clear MTVAL on breakpoint exception if flag is true.
    /// Otherwise, set MTVAL to the virtual address of the instruction.
    void enableClearMtvalOnEbreak(bool flag)
    { clearMtvalOnEbreak_ = flag; }

    /// Clear MTVAL if we take an exception because of a failed
    /// vl multiple of egs constraint.
    void enableClearMtvalOnEgs(bool flag)
    { clearMtvalOnEgs_ = flag; }

    /// Clear MTINST/HTINST on cbo.inval if flag is true.
    void enableClearTinstOnCboInval(bool flag)
    { clearTinstOnCboInval_ = flag; }

    /// When flag is true, align to cache line boundary the cbo/cmo instruction effective
    /// address before doing address translation: MTVAL/STVAL value on exception will be
    /// the aligned address.
    void enableAlignCboAddress(bool flag)
    { alignCboAddr_ = flag; }

    /// Clear MTINST/HTINST on cbo.flush if flag is true.
    void enableClearTinstOnCboFlush(bool flag)
    { clearTinstOnCboFlush_ = flag; }

    /// Clear MTINST/HTINST on lr/sc if flag is true.
    void enableClearTinstOnLrSc(bool flag)
    { clearTinstOnLrSc_ = flag; }

    /// Clear MTINST/HTINST on a trap of an amo (Zaamo, Zacas including amocas, Zabha)
    /// instruction if flag is true. Zalasr instructions always clear it.
    void enableClearTinstOnAmo(bool flag)
    { clearTinstOnAmo_ = flag; }

    /// Enable the functionality of the PMAMASK CSRs. Default is true. When disabled the
    /// CSRs can still be read/written but their values will have no effect on the PMA
    /// regions.
    void enablePmamasks(bool flag)
    {
      pmaMgr_.enableAddressMasks(flag);
      syncPmamgrToPmacfg();  // Re-compute the masks from the PMAMASK* CSRs.
    }

    /// Enable/disable clearing of reservation set after xRET
    void enableCancelLrOnTrap(bool flag)
    { cancelLrOnTrap_ = flag; }

    /// Enable/disable clearing of reservation set on entering debug mode.
    void enableCancelLrOnDebug(bool flag)
    { cancelLrOnDebug_ = flag; }

    /// Enable/disable misaligned access. If disabled then misaligned
    /// ld/st will trigger an exception.
    void enableMisalignedData(bool flag)
    {
      misalDataOk_ = flag;
      pmaMgr_.enableMisalignedData(flag);
    }

    /// Make misaligned exceptions have priority over page/access fault.
    void misalignedExceptionHasPriority(bool flag)
    { misalHasPriority_ = flag; }

    /// If flag is true, a load/store/AMO whose two parts lie in pages with different
    /// cacheability takes an address-misaligned exception.
    void misalOnCacheabilityCross(bool flag)
    { misalOnCacheabilityCross_ = flag; }

    /// If flag is true, a non-cacheable load/store/AMO that crosses a cache line
    /// boundary takes an address-misaligned exception.
    void misalOnNcLineCross(bool flag)
    { misalOnNcLineCross_ = flag; }

    /// By default, we fully translate misaligned accesses first before determining
    /// exceptions arising from the PA. Enabling this flag will make us fully evaluate
    /// the lower address in a misaligned access before translating the higher address.
    /// This can affect whether we raise a page fault or an access fault on the same
    /// arch state.
    void enableInSeqnMisaligned(bool flag)
    { inSeqnMisaligned_ = flag; }

    /// Return current privilege mode.
    PrivilegeMode privilegeMode() const
    { return privMode_; }

    /// Defer interrupts received (to be taken later). This is for testbench to control
    /// when interrupts are handled without affecting architectural state. Each set bit in
    /// val deferrs interrupt associated with corresponding bit in MIP. Non-deferred
    /// interrupts in MIP are considered for delivery every instruction.
    void setDeferredInterrupts(URV val)
    { deferredInterrupts_ = val; }

    /// Return the mask of deferred interrupts.
    URV deferredInterrupts()
    { return deferredInterrupts_; }

    /// Defer NMIs received (to be taken later). This is for testbench to control when
    /// NMIs are handled without affecting architectural state.
    void setDeferredNmis(uint64_t val)
    { deferredNmis_ = val; }

    /// Return the mask of deferred NMIs.
    uint64_t deferredNmis()
    { return deferredNmis_; }

    /// Return true if the given non maskable interrupt is deferred.
    bool isDeferredNmi(uint64_t nmi)
    {
      if (nmi < sizeof(deferredNmis_)*8)
        return ((deferredNmis_ >> nmi) & 1) != 0;
      return false;
    }

    /// Set number of TLB entries.
    void setTlbSize(unsigned size)
    { virtMem_.setTlbSize(size); }

    /// Debug method: print address translation table.
    void printPageTable(std::ostream& out) const
    { virtMem_.printPageTable(out); }

    /// Add the lines of the instruction just executed at currPc_ (physical address
    /// physPc) to the instruction line trace: both lines of one crossing a line.
    void traceInstructionLines(uint64_t physPc)
    {
      memory_.traceInstructionLine(currPc_, physPc);
      if (memory_.getLineNumber(fetchPhysAddr2_) != memory_.getLineNumber(physPc))
        memory_.traceInstructionLine(currPc_ + 2, fetchPhysAddr2_);
    }

    /// Trace the last n branches to the given file. No tracing is
    /// done if n is 0.
    void traceBranches(const std::string& file, uint64_t n)
    { branchTraceFile_ = file; branchBuffer_.resize(n); }

    /// Write the collected branch traces to the file at the given path.
    bool saveBranchTrace(const std::string& path, bool compress = false);

    /// Restore the collected branch traces at the given path.
    bool loadBranchTrace(const std::string& path, bool compress = false);

    /// Same as branch trace but for explicit cache accesses.
    void traceCacheAccesses(const std::string& file, uint64_t n)
    {
      cacheTraceFile_ = file;
      cacheBuffer_.resize(n);
      traceCacheOn_ = n > 0 and not file.empty();
    }

    bool saveCacheTrace(const std::string& path, bool compress = false);

    bool loadCacheTrace(const std::string& path, bool compress = false);

    /// Set behavior of first access to a virtual memory page: Either
    /// we take a page fault (flag is true) or we update the A/D bits
    /// of the PTE. When V is on, this applies to the first stage (VS)
    /// translation.
    void setFaultOnFirstAccess(bool flag)
    { virtMem_.setFaultOnFirstAccess(flag); }

    /// Similar to setFaultOnFirstAccess but applies to the first stage
    /// of 2-stage translation.
    void setFaultOnFirstAccessStage1(bool flag)
    { virtMem_.setFaultOnFirstAccessStage1(flag); }

    /// Similar to setFaultOnFirstAccess but applies to the second stage
    /// of 2-stage translation.
    void setFaultOnFirstAccessStage2(bool flag)
    { virtMem_.setFaultOnFirstAccessStage2(flag); }

    /// Translate virtual address without updating TLB or updating/checking A/D bits of
    /// PTE. Return ExceptionCause::NONE on success or fault/access exception on
    /// failure. If successful set pa to the physical address. With useTlb false,
    /// always walk the page table.
    ExceptionCause transAddrNoUpdate(uint64_t va, PrivilegeMode pm,
				     bool twoStage, bool r,
				     bool w, bool x, uint64_t& pa, bool useTlb = true)
    { return virtMem_.transAddrNoUpdate(va, pm, twoStage, r, w, x, pa, useTlb); }

    /// Return the paging mode before last executed instruction.
    VirtMem::Mode lastPageMode() const
    { return lastPageMode_; }

    /// Return the VS paging mode before last executed instruction.
    VirtMem::Mode lastVsPageMode() const
    { return lastVsPageMode_; }

    /// Return the 2nd stage paging mode before last executed instruction.
    VirtMem::Mode lastPageModeStage2() const
    { return lastPageModeStage2_; }

    /// Return the current paging mode
    VirtMem::Mode pageMode() const
    { return virtMem_.mode(); }

    /// Return the current virtual mode (V bit).
    bool virtMode() const
    { return virtMode_; }

    /// Return the virtual mode before last executed instruction.
    bool lastVirtMode() const
    { return lastVirt_; }

    /// Return true if in debug mode.
    bool lastDebugMode() const
    { return lastDm_; }

    /// Return the table walks of the fetch address translations of the last executed
    /// instruction. Each page table walk is the set of PTE addresses referenced in
    /// translating a virtual address (VA) to a physical address (PA), or a guest VA to a
    /// guest PA, or a guest PA to a supervisor PA. The PTE addresses in the stage2
    /// address translations get their own walks and are not included in the stage1 walks.
    const std::vector<VirtMem::Walk>& getFetchPageTableWalks() const
    { return virtMem_.getFetchWalks(); }

    /// Return the table walks of the data address translations of the last executed
    /// instruction. See getFetchTableWalks.
    const std::vector<VirtMem::Walk>& getDataPageTableWalks() const
    { return virtMem_.getDataWalks(); }

    /// This is provided for backward compatibility and should not be used as it is not
    /// well defined for two stage translation. Fill the addrs vector (cleared on entry)
    /// with the PTE addresses of the ith fetch/data page table walk of the last executed
    /// instruction. Make addrs empty if i is out of bounds.
    void getPageTableWalkEntries(bool isFetch, unsigned i, std::vector<uint64_t>& addrs) const
    {
      addrs.clear();
      const auto& walks = isFetch ? getFetchPageTableWalks() : getDataPageTableWalks();
      if (i < walks.size())
        for (auto addr : walks.at(i).pteAddrs())
          addrs.push_back(clearSteeBits(addr));
    }

    /// Return PMP manager associated with this hart.
    const auto& pmpManager() const
    { return pmpMgr_; }

    /// Return PMA manager associated with this hart.
    const auto& pmaManager() const
    { return pmaMgr_; }

    /// Get the PMP registers accessed by last executed instruction
    void getPmpsAccessed(std::vector<PmpManager::PmpTrace>& pmps) const
    {
      pmps.clear();
      pmps = pmpMgr_.getPmpTrace();
    }

    /// Get PMP associated with an address
    Pmp getPmp(PrivilegeMode pm, uint64_t addr, unsigned size) const
    { return pmpMgr_.getPmp(pm, addr, size); }

    /// Print current PMP map matching a particular address.
    void printPmps(std::ostream& os, uint64_t address) const
    { pmpMgr_.printPmps(os, address); }

    /// Print current PMP map.
    void printPmps(std::ostream& os) const
    { pmpMgr_.printPmps(os); }

    // Get the PMAs accessed by the last executed instruction
    void getPmasAccessed(std::vector<PmaManager::PmaTrace>& pmas) const
    {
      pmas.clear();
      pmas = pmaMgr_.getPmaTrace();
    }

    /// Print current PMA map matching a particular address.
    void printPmas(std::ostream& os, uint64_t address) const
    { pmaMgr_.printPmas(os, address); }

    /// Print current PMA map.
    void printPmas(std::ostream& os) const
    { pmaMgr_.printPmas(os); }

    /// Invalidate whole cache.
    void invalidateDecodeCache();

    /// Register a callback to be invoked before a CSR instruction
    /// accesses its target CSR. Callback is invoked with the
    /// hart-index (hart index in system) and CSR number. This is for
    /// the SOC (system on chip) model.
    void registerPreCsrInst(std::function<void(unsigned, CsrNumber)> callback)
    { preCsrInst_ = std::move(callback); }

    /// Register a callback to be invoked after a CSR accesses its
    /// target CSR, or in the case of an exception, after the CSR
    /// instruction takes the exception.  Callback is invoked with the
    /// hart-index (hart index in system) and CSR number. This is for
    /// the SOC model.
    void registerPostCsrInst(std::function<void(unsigned, CsrNumber)> callback)
    { postCsrInst_ = std::move(callback); }

    /// Callback to invoke before the execution of an instruction.
    void registerPreInst(std::function<void(Hart<URV>&, bool&, bool&)> callback)
    { preInst_ = std::move(callback); }

    /// Define/re-define a physical memory attribute region at index ix. Region addresses
    /// are between low and high inclusive. To define a 1024-byte region at address zero
    /// we would set low to zero and high to 1023. Regions are checked in order and the
    /// first matching region applies.
    bool definePmaRegion(unsigned ix, uint64_t low, uint64_t high, Pma pma)
    { return pmaMgr_.defineRegion(ix, low, high, pma); }

    /// Return true if given address is within a memory mapped register.
    bool isMemMappedReg(size_t addr) const
    { return pmaMgr_.isMemMappedReg(addr); }

    /// Mark as invalid entry with the given index.
    void invalidatePmaEntry(unsigned ix)
    { pmaMgr_.invalidateEntry(ix); }

    /// Allow/disallow non-cachable regions to have AMO.
    void allowAmoInNonCachable(bool flag)
    {
      pmaMgr_.setAmoInNc(flag);
      syncPmamgrToPmacfg();
    }

    /// If flag is true, an instruction fetch from a page whose PBMT is IO takes an
    /// instruction access fault (an implementation may override additional PMAs of a page
    /// with PBMT=IO, Svpbmt). If false (the default), such a fetch is performed.
    void enableFetchFromIoPbmtAccessFault(bool flag)
    { fetchFromIoPbmtAccessFault_ = flag; }

    /// Allow/disallow IO regions to have AMO.
    void allowAmoInIo(bool flag)
    {
      pmaMgr_.setAmoInIo(flag);
      syncPmamgrToPmacfg();
    }

    /// Allow/disallow IO regions to have LR/SC.
    void allowRsrvInIo(bool flag)
    {
      pmaMgr_.setRsrvInIo(flag);
      syncPmamgrToPmacfg();
    }

    /// Allow/disallow non-cacheable regions to have LR/SC.
    void allowRsrvInNonCacheable(bool flag)
    {
      pmaMgr_.setRsrvInNc(flag);
      syncPmamgrToPmacfg();
    }

    /// Give the cacheable regions defined by PMACFG CSRs the given misaligned-atomic
    /// granule (zero for none). Return false if the granule is not valid.
    bool setPmacfgMisalAtomicGranule(unsigned g)
    {
      if (not pmaMgr_.setPmacfgMisalAtomicGranule(g))
        return false;
      syncPmamgrToPmacfg();
      return true;
    }

    void setAllowAmoInNonCachable(bool flag)  // Backward compatible. 
    { allowAmoInNonCachable(flag); } 

    void setAllowAmoInIo(bool flag)  // Backwared compatible.
    { allowAmoInIo(flag); }

    /// Update the Pmamgr regions corresponding to the defined PMACFG CSRs.  This is done
    /// whenever we change the configuration to allow/disallow AMOs in IO/NC regions.
    void syncPmamgrToPmacfg();

    /// Called after a change to a PMACFG CSR to update PMA regions. Return true on
    /// success and false if num is not that of PMACFG CSR.
    bool processPmacfgChange(CsrNumber num, URV newVal);

    /// Called after a change to a PMAMASK CSR to update PMA regions. Return true on
    /// success and false if num is not that of PMAMASK CSR.
    bool processPmamaskChange(CsrNumber num);

    /// Define a memory mapped register with the given mask and size at the word-aligned
    /// word with the given address. Return true on success and false if given address is
    /// not in a memory mapped region. The size must be 4 or 8. The address must be
    /// word/double-word aligned for size 4/8.
    bool defineMemMappedRegister(uint64_t addr, uint64_t mask, unsigned size, Pma pma)
    { return pmaMgr_.defineMemMappedReg(addr, mask, size, pma); }

    /// Unpack the memory protection information defined by the given
    /// physical memory protection entry (entry 0 corresponds to
    /// PMPADDR0, ... 63 to PMPADDR63). Return true on success setting
    /// type, mode, locked, low and high to the corresponding values
    /// associated with the entry. If entry mode is off the low and
    /// high will be set to zero. Return false on failure (entry
    /// index out of bounds or corresponding CSR not implemented).
    bool unpackMemoryProtection(unsigned entryIx, Pmp& pmp,
                                uint64_t& low, uint64_t& high) const;

    /// Force floating point rounding mode to the given mode
    /// regardless of the setting of the FRM CSR. This is useful for
    /// testing/bringup.
    void forceRoundingMode(RoundingMode mode)
    { forcedRounding_ = mode; forceRounding_ = true; }

    /// When flag is true, an instruction that may set floating point exception flags
    /// marks MSTATUS.FS dirty even if it sets none.
    void enableFsDirtyWithoutFlags(bool flag)
    { fsDirtyWithoutFlags_ = flag; }

    /// Enable logging in CSV (comma separated values) format.
    void enableCsvLog(bool flag)
    { csvTrace_ = flag; }

    /// Enable basic block stats if given file is non-null. Print
    /// stats every instCount instructions.
    void enableBasicBlocks(util::file::SharedFile file, uint64_t instCount)
    { bbFile_ = std::move(file); bbLimit_ = instCount; }

    /// Enable memory consistency model.
    void setMcm(std::shared_ptr<Mcm<URV>> mcm,
                std::shared_ptr<TT_CACHE::Cache> fetchCache,
                std::shared_ptr<TT_CACHE::Cache> dataCache);

    using PerfApi = TT_PERF::PerfApi<URV>;

    /// Enable performance model API.
    void setPerfApi(std::shared_ptr<PerfApi> perfApi);

    /// Enable instruction line address tracing.
    void enableInstructionLineTrace(bool flag)
    { instrLineTrace_ = flag; }

    /// Enable instruction line address tracing.
    void enableDataLineTrace(bool flag)
    { dataLineTrace_ = flag; }

    /// Enable/disable page-table-walk info in log.
    void tracePtw(bool flag)
    { tracePtw_ = flag; }

    /// When true, SEED reads derive from the instruction count instead of drawing host
    /// entropy, so they repeat across runs. Default false.
    void enableReproducibleSeed(bool flag);

    // PC after an NMI is nmi_vec when flag is false; otherwise, it is nmi_vec +
    // cause*4. Similarly after an exception while in the nmi interrupt handler, the PC is
    // is nmi_excetion_vec when flag is false; otherwise, it is nmi_exception_vec +
    // cause*4.
    void indexedNmi(bool flag)
    { indexedNmi_ = flag; }

    /// Enable/disable PMP access trace
    void tracePmp(bool flag)
    { pmpMgr_.enableTrace(flag); }

    /// Enable/disable PMA access trace
    void tracePma(bool flag)
    { pmaMgr_.enableTrace(flag); }

    /// Enable/disable top-of-range mode in pmp configurations.
    void enablePmpTor(bool flag)
    { pmpMgr_.enableTor(flag); }

    /// Enable/disable top-of-range mode in pmp configurations.
    void enablePmpNa4(bool flag)
    { pmpMgr_.enableNa4(flag); }

    Syscall<URV>& getSyscall()
    { return syscall_; }

    /// Save snapshot of registers (PC, integer, floating point, CSR) into file
    bool saveSnapshotRegs(const std::string& path);

    // Load snapshot of registers (PC, integer, floating point, CSR) into file
    bool loadSnapshotRegs(const std::string& path);

    // Define time scaling factor such that the time value increment period
    // is scaled down by 2^N.
    void setTimeDownSample(unsigned n)
    { timeDownSample_ = n; }

    /// Return true if external interrupts are enabled and one or more
    /// external interrupt that is pending is also enabled. Set cause
    /// to the type of interrupt if one is possible, nextMode/nextVirt to
    /// which mode it should be taken; otherwise, leave
    /// it unmodified. If more than one interrupt is possible, set
    /// cause to the possible interrupt with the highest priority.
    bool isInterruptPossible(InterruptCause& cause, PrivilegeMode& nextMode, bool& nextVirt, bool& hvi) const;

    /// Return true if this hart would take an interrupt if the interrupt
    /// pending CSRs would have the given value. Do not change MIP, do not
    /// change processor state. If interrupt is possible, set cause
    /// to the interrupt cause, nextMode/nextVirt to which mode it
    /// should be taken; otherwise, leave cause unmodified.
    bool isInterruptPossible(URV mipValue, URV sipValue, URV vsipValue,
                              InterruptCause& cause, PrivilegeMode& nextMode,
                              bool& nextVirt, bool& hvi) const;

    /// Configure the debug module address range.
    void setDebugModuleAddrRange(uint64_t start, uint64_t end)
    {
      dmAddrStart_ = start;
      dmAddrEnd_ = end;
    }

    /// Return true if the given physical address is in the debug module address range.
    bool isDebugModuleAddr(uint64_t pa) const
    { return pa >= dmAddrStart_ and pa < dmAddrEnd_; }

    /// Configure this hart to set its program counter to the given addr on entering debug
    /// mode. If addr bits are all set, then the PC is not changed on entering debug mode.
    void setDebugParkLoop(URV addr)
    { debugParkLoop_ = addr; }

    /// Configure the size of the debug park loop program buffer. See setDebygParkLoop.
    void setDebugParkLoopBytes(URV bytes)
    { debugParkLoopBytes_ = bytes; }

    /// Return true if the hart is in the debug park loop (DPL): debug park loop is
    /// defined and an EBREAK exception was seen. We leave DPL when ebreak instruction is
    /// executed.
    bool inDebugParkLoop() const
    { return inDebugParkLoop_; }

    /// Return true if given physical address is in the debug park loop address range.
    /// Return false if no debug park loop is defined in this hart.
    bool isParkLoopAddr(uint64_t pa) const
    {
      return (hasDebugParkLoop() and pa >= debugParkLoop_ and
              pa < (debugParkLoop_ + debugParkLoopBytes_));
    }

    /// Configure this hart to set its program counter to the given
    /// addr on encountering a trap (except breakpoint) during debug
    /// mode. If addr bits are all set, then the PC is not changed on
    /// a trap.
    void setDebugTrapAddress(URV addr)
    { debugTrapAddr_ = addr; }

    /// Make MRET, SRET, MNRET, MIPOPRET and SIPOPRET illegal in debug mode when flag is
    /// true. The debug spec leaves them unspecified there.
    void enableDebugModeXretIllegal(bool flag)
    { debugModeXretIllegal_ = flag; }

    /// Return true a park loop is defined for debug mode.
    bool hasDebugParkLoop() const
    { return debugParkLoop_ != ~URV(0); }

    /// Associate given IMSIC with this hart and define the address
    /// space for all IMSICs in the system.
    void attachImsic(std::shared_ptr<TT_IMSIC::Imsic> imsic,
		     uint64_t mbase, uint64_t mend,
		     uint64_t sbase, uint64_t send,
		     std::function<bool(uint64_t, unsigned, uint64_t&)> readFunc,
		     std::function<bool(uint64_t, unsigned, uint64_t)> writeFunc,
                     bool trace)
    {
      imsic_ = imsic;
      imsicMbase_ = mbase; imsicMend_ = mend;
      imsicSbase_ = sbase; imsicSend_ = send;
      imsicRead_ = std::move(readFunc);
      imsicWrite_ = std::move(writeFunc);
      imsic_->enableTrace(trace);
      csRegs_.attachImsic(imsic);

      using IC = InterruptCause;
      imsic_->attachMInterrupt([this] (bool flag) {
          URV mipVal = csRegs_.overrideWithMvip(csRegs_.peekMipRaw());
          URV prev = mipVal;

          if (flag)
	    mipVal = mipVal | (URV(1) << URV(IC::M_EXTERNAL));
          else
	    mipVal = mipVal & ~(URV(1) << URV(IC::M_EXTERNAL));

          if (mipVal != prev)
            csRegs_.poke(CsrNumber::MIP, mipVal);
        });

      imsic_->attachSInterrupt([this] (bool flag) {
	  setSeiPin(flag);
        });

      imsic_->attachGInterrupt([this] (bool flag, unsigned guest) {
	  setHgeipBit(guest, flag);
        });
    }

    /// Set or clear the given guest external interrupt bit in HGEIP.
    void setHgeipBit(unsigned guest, bool flag)
    {
      URV gip = csRegs_.peekHgeip();
      gip = flag ? (gip | (URV(1) << guest)) :  (gip & ~(URV(1) << guest));
      csRegs_.poke(CsrNumber::HGEIP, gip);
    }

    void attachPci(std::shared_ptr<Pci> pci)
    { pci_ = std::move(pci); }

    void attachAplic(std::shared_ptr<TT_APLIC::Aplic> aplic)
    { aplic_ = std::move(aplic); }

    void attachAclic(std::shared_ptr<TT_ACLIC::Aclic> aclic)
    { aclic_ = aclic; csRegs_.attachAclic(aclic); }

    void attachIommu(std::shared_ptr<TT_IOMMU::Iommu> iommu)
    { iommu_ = std::move(iommu); }

    /// Return true if given extension is enabled.
    constexpr bool extensionIsEnabled(RvExtension ext) const
    {
      return ext_enabled_.test(static_cast<std::size_t>(ext));
    }

    /// Force processTimerInterrupt to fully re-evaluate on its next call. Must be
    /// invoked whenever a timer input (a threshold CSR, MIP/MVIP/HVIP, an alarm, or
    /// the sw-interrupt doorbell) changes.
    void markTimerStale() { timerStateStale_ = true; }

    /// Post a software interrupt to this hart.
    void setSwInterrupt(uint8_t value)
    { swInterrupt_.value_ = value; markTimerStale(); }

    template <McmMem C>
    constexpr TT_CACHE::Cache& getMcmCache() 
    { return (C == McmMem::Fetch)? *fetchCache_ : *dataCache_; }

    template <McmMem C>
    constexpr const TT_CACHE::Cache& getMcmCache() const
    { return (C == McmMem::Fetch)? *fetchCache_ : *dataCache_; }

    /// Fetch a cache line.
    template <McmMem C>
    bool mcmCacheInsert(uint64_t addr)
    {
      addr = clearSteeBits(addr);
      auto& cache = getMcmCache<C>();
      bool ok = cache.addLine(addr);
      if (not ok)
        cache.removeLine(addr);
      return ok;
    }

    /// Evict a cache line.
    template <McmMem C>
    bool mcmCacheEvict(uint64_t addr)
    {
      addr = clearSteeBits(addr);
      auto& cache = getMcmCache<C>();
      cache.removeLine(addr);
      return true;
    }

    /// Writes line into memory.
    template <McmMem C>
    bool mcmCacheWriteback(uint64_t addr, const std::vector<uint8_t>& rtlData,
                           uint64_t rtlMask = 0, bool exact = true)
    {
      addr = clearSteeBits(addr);
      static_assert(C == McmMem::Data);
      auto& cache = getMcmCache<C>();
      return cache.writebackLine(addr, rtlData, rtlMask, exact);
    }

    /// Poke given byte if corresponding line is in the cache. Otherwise, no-op.
    template <McmMem C>
    bool pokeMcmCache(uint64_t addr, uint8_t byte)
    {
      addr = clearSteeBits(addr);
      auto& cache = getMcmCache<C>();
      bool poked = cache.poke(addr, byte);
      // A committed store that lands in the MCM data cache (rather than memory_)
      // bypasses the Memory::write/poke invalidation observer; keep the page-walk
      // PTE cache coherent by invalidating here too. (The page-table walk reads
      // the data cache via peekMemory under mcm_+dataCache_.)
      if constexpr (C == McmMem::Data)
        if (poked)
          virtMem_.invalidatePteCache(addr, 1);
      return poked;
    }

    /// Return data (if it exists) within cache. May perform multiple peeks
    /// for cache-line crossing accesses.
    template <McmMem C, typename SZ>
    bool peekMcmCache(uint64_t addr, SZ& data) const
    {
      addr = clearSteeBits(addr);
      // const auto& cache = getMcmCache<C>();
      if ((addr & (sizeof(SZ) - 1)) == 0)
        {
          if (not getMcmCache<C>().read(addr, data))
            return memory_.peek(addr, data);
          return true;
        }
      
      bool ok = true;
      for (unsigned i = 0; i < sizeof(SZ); ++i)
        {
          uint8_t byte = 0;
          if (not getMcmCache<C>().read(addr + i, byte))
            ok = ok and memory_.peek(addr + i, byte);
          data |= (SZ(byte) << (i*8));
        }
      return ok;
    }

    /// Return pointer to the memory consistency model object.
    std::shared_ptr<Mcm<URV>> mcm()
    { return mcm_; }

    /// Config vector engine for updating whole mask register for mask-producing
    /// instructions (if flag is false, we only update body and tail elements; otherwise,
    /// we update body, tail, and elements within VLEN beyond tail).
    void configVectorUpdateWholeMask(bool flag)
    { vecRegs_.configUpdateWholeMask(flag); }

    /// When flag is true, trap on invalid/unsupported vtype configurations in vsetvl,
    /// vsetvli, vsetivli. When flag is false, set vtype.vill instead.  .
    void configVectorTrapVtype(bool flag)
    { vecRegs_.configVectorTrapVtype(flag); }

    /// Configure the matrix (Zvt) unit: Set the tile dimension TE (tile elements).
    /// The tile state occupies 16*TE*TE bytes. Caller must check that TE is a power
    /// of 2, at least 4, and at most min(VLEN/4, 8192).
    void configMatrix(unsigned te)
    { zvtState_.config(te); }

    /// When flag is true, use binary tree reduction for vfredusum and vfwredusum.
    void configVectorFpUnorderedSumRed(ElementWidth ew, bool flag)
    { vecRegs_.configVectorFpUnorderedSumRed(ew, flag); }

    /// If flag is true, apply NaN canonicalization to vfredusum/vfwredusum result.
    void configVectorFpUnorderedSumCanonical(ElementWidth ew, bool flag)
    { vecRegs_.configVectorFpUnorderedSumCanonical(ew, flag); }

    /// If flag is true, vfredusum/vfwredusum with vl > 0 and no active element
    /// return vs1[0] unchanged and raise no flags.
    void configVectorFpUnorderedSumNoActivePassthrough(ElementWidth ew, bool flag)
    { vecRegs_.configVectorFpUnorderedSumNoActivePassthrough(ew, flag); }

    /// If flag is true, tree-mode vfredusum/vfwredusum add the elements of the
    /// row with 64-bit chunk folding.
    void configVectorFpUnorderedSum256bChunk64bFold(ElementWidth ew, bool flag)
    { vecRegs_.configVectorFpUnorderedSum256bChunk64bFold(ew, flag); }

    /// Configure the RVBNA (bulk-normalized dot-product) partition size (n) for the given
    /// SEW. Unset (0, the default) means exactly one partition (n = vlmax).
    void configVectorDotProdPartitionSize(ElementWidth ew, unsigned n)
    { vecRegs_.configVectorDotProdPartitionSize(ew, n); }

    /// Configure the RVBNA partition scheme for the given SEW. Only Linear is currently
    /// implemented.
    void configVectorDotProdPartitionScheme(ElementWidth ew, DotProdPartitionScheme s)
    { vecRegs_.configVectorDotProdPartitionScheme(ew, s); }

    /// If flag is true, we always mark vector state as dirty when instruction would
    /// update vector register, regardless of whether the register is updated.
    void configVectorAlwaysMarkDirty(bool flag)
    { vecRegs_.configAlwaysMarkDirty(flag); }

    /// If flag is true and always_mark_dirty is also true, do not mark VS dirty for
    /// instructions with VL=0 that modify no vector state.
    void configVectorAlwaysMarkDirtySkipVlZero(bool flag)
    { vecRegs_.configAlwaysMarkDirtySkipVlZero(flag); }

    /// If flag is true, then always_mark_dirty applies to vector load instructions; otherwise,
    /// it does not. Default is true.
    void configVectorAlwaysMarkDirtyCoversLoad(bool flag)
    { vecRegs_.configAlwaysMarkDirtyCoversLoad(flag); }

    /// If flag is true, vmv<nr>r.v instructions ignore vtype.vill setting.
    void configVmvrIgnoreVill(bool flag)
    { vecRegs_.configVmvrIgnoreVill(flag); }

    /// Configure the mask defining which bits of a physical address must be zero for the
    /// address to be considered valid when STEE (static trusted execution environment)
    /// is enabled. A bit set in the given mask must correspond to a zero bit in a physical
    /// address; otherwise, the STEE will deem the physical address invalid.
    void configSteeZeroMask(uint64_t mask)
    { stee_.configZeroMask(mask); }

    /// Configure the mask defining the bits of physical address that must be one for the
    /// address to be considered secure when STEE is enabled. For example if bit 55 of
    /// the given mask is 1, then an address with bit 55 set will be considered secure.
    void configSteeSecureMask(uint64_t mask)
    { stee_.configSecureMask(mask); }

    /// Configure the region of memory that is considered secure and that requires secure
    /// access when STEE is enabled. This is purely for testing as the secure region is a
    /// property of the platform.
    void configSteeSecureRegion(uint64_t low, uint64_t high)
    { stee_.configSecureRegion(low, high); }

    /// Trap read operations on insecure access to a secure region when flag is true;
    /// otherwise, let the secure device decide what to do (in Whisper device returns
    /// zero).
    void configSteeTrapRead(bool flag)
    { steeTrapRead_ = flag; }

    /// Enable STEE.
    void enableStee(bool flag)
    {
      steeEnabled_ = flag; csRegs_.enableStee(flag);
      virtMem_.flushPteCache();  // STEE config change: drop possibly-affected PTEs.
    }

    /// Clear STEE related bits from the given physical address if address is
    /// secure. No-op if STEE is not enabled.
    uint64_t clearSecureAddressSteeBits(uint64_t addr)
    {
      if (not steeEnabled_)
        return addr;
      bool secure = not stee_.isInsecureAddress(addr);
      return secure ? stee_.clearSteeBits(addr) : addr;
    }

    /// Clear STEE related bits from the given physical address. No-op if STEE is not
    /// enabled.
    uint64_t clearSteeBits(uint64_t addr) const
    {
      if (not steeEnabled_)
        return addr;
      return stee_.clearSteeBits(addr);
    }

    /// Return true if ACLINT is configured.
    bool hasAclint() const
    { return aclintSize_ > 0; }

    /// Return true if hart has a set of time-compare addresses setting addr
    /// to the their base address.
    bool hasAclintTimeCompare(uint64_t& addr) const
    {
      if (aclintMtimeCmpStart_ < aclintMtimeCmpEnd_)
	{
	  addr = aclintMtimeCmpStart_;
	  return true;
	}
      return false;
    }

    /// Set the CLINT alarm to the given value.
    void setAclintAlarm(uint64_t value)
    { aclintAlarm_ = value; markTimerStale(); }

    uint64_t getAclintAlarm() const
    { return aclintAlarm_; }

    void enableRoiRange(bool flag)
    { traceOn_ = not flag; hasRoiRange_ = flag; }

    bool hasRoiTraceEnabled() const
    { return hasRoiRange_; }

    bool traceOn() const
    { return traceOn_; }

    /// Snapshot support: the state of a run that is not architectural. Whether the
    /// region of interest is active, the executed instruction count (with --roi the
    /// snapshot's "po" holds the ROI count instead) and the position within the time
    /// tick (see tickTime).
    struct RunState
    {
      bool roiActive = false;
      uint64_t execCount = 0;
      uint64_t timeSample = 0;
    };

    RunState getRunState() const
    { return RunState{traceOn_, execCount_, timeSample_}; }

    /// Without --roi the executed instruction count is the snapshot's "po", as
    /// for older snapshots: in a snapshot taken with --roi, where "po" holds the
    /// ROI count, it would otherwise become the count since boot, while the
    /// --snapshotperiod (and -m) counts of a run without --roi from such a
    /// snapshot are counted from its ROI count.
    void setRunState(const RunState& state)
    {
      if (hasRoiRange_)
        {
          traceOn_ = state.roiActive;
          execCount_ = state.execCount;
        }
      timeSample_ = state.timeSample;
    }

    /// Fetch an instruction from the given virtual address. Return ExceptionCause::None
    /// on success. Return exception cause on fail. If successful set pysAddr to the
    /// physical address corresponding to the given virtual address, gPhysAddr to the
    /// guest physical address (0 if not in VS/VU mode), and instr to the fetched
    /// instruction. If a fetch crosses a page boundary then physAddr2 will be the address
    /// of the other paget, otherwise physAddr2 will be the same as physAddr.
    ExceptionCause fetchInstNoTrap(uint64_t& virAddr, uint64_t& physAddr, uint64_t& physAddr2,
				   uint64_t& gPhysAddr, uint32_t& instr);

    /// Return true if the given address is that of tohost.
    bool isToHostAddr(uint64_t addr) const
    { return toHostValid_ and (addr == toHost_ or addr == toHost_ + 4); }

    bool isDeviceAddr(uint64_t addr) const
    {
        return isAclintAddr(addr) or
            isImsicAddr(addr) or
            isPciAddr(addr) or
            isAplicAddr(addr) or
            isIommuAddr(addr) or
            isIntGenAddr(addr);
    }

    /// Return true if the given address is in the range of the interrupt generator.
    bool isIntGenAddr(uint64_t addr) const
    { return addr - intGenBase_ < intGenSize_; }

    /// Return true if the given address is in the range of the ACLINT device.
    bool isAclintAddr(uint64_t addr) const
    { return hasAclint() and addr >= aclintBase_ and addr < aclintBase_ + aclintSize_; }

    /// Return true if the given adress is that of the timer of the ACLINT device.
    bool isAclintMtimeAddr(uint64_t addr) const
    { return addr >= aclintMtimeStart_ and addr < aclintMtimeEnd_; }

    /// Return true if given address is in the range of the IMSIC device.
    bool isImsicAddr(uint64_t addr) const
    {
      return (imsic_ and ((addr >= imsicMbase_ and addr < imsicMend_) or
			  (addr >= imsicSbase_ and addr < imsicSend_)));
    }

    /// Return true if the given address is in the range of the PCI decice.
    bool isPciAddr(uint64_t addr) const
    { return pci_ and pci_->contains_addr(addr); }

    /// Return true if the given address is in the range of the APLIC decice.
    bool isAplicAddr(uint64_t addr) const
    { return aplic_ and aplic_->containsAddr(addr); }

    /// Return true if the given address is in the range of the IOMMU decice.
    bool isIommuAddr(uint64_t addr) const
    { return iommu_ and iommu_->containsAddr(addr); }

    /// Return true if there is one or more active performance counter (a counter that is
    /// assigned a valid event).
    bool hasActivePerfCounter() const
    { return csRegs_.mPerfRegs_.hasActiveCounter(); }

    /// Skip cancel-lr in wrs_sto/wrs_nto if flag is false. This is used in
    /// server/interactive mode where the driver (test-bench) will do an explicit
    /// cancel-lr at the right time.
    void setWrsCancelsLr(bool flag)
    { wrsCancelsLr_ = flag; }

    /// Set value to the value read from the device associated with the given physical
    /// address.
    void deviceRead(uint64_t pa, unsigned size, uint64_t& value);

    /// Write the given value to the device associated with the given physical address.
    /// address.
    template <typename STORE_TYPE>
    void deviceWrite(uint64_t pa, STORE_TYPE value);

    /// Set current privilege mode.
    void setPrivilegeMode(PrivilegeMode m)
    {
      privMode_ = m;
      updateBigEndian();   // Data endianness follows the mode (MBE/SBE/UBE).
      applySpmcntrpmf();   // Mode filtering for MCYCLE/MINSTRET
    }

    /// Enable/disable virtual (V) mode.
    void setVirtualMode(bool mode)
    {
      virtMode_ = mode;
      csRegs_.setVirtualMode(mode);
      if (mode)
	updateCachedVsstatus();
      updateAddressTranslation();

      applySpmcntrpmf();     // Mode filtering for MCYCLE/MINSTRET
    }

    /// Increment time base and timer value.
    inline void tickTime()
    {
      // The test bench will sometime disable auto-incrementing the timer.
      if (autoIncrementTimer_)
        {
          timeSample_++;
          if (timeSample_ >= (URV(1) << timeDownSample_) * numHarts_) {
            atomic_ref(time_).fetch_add(1, std::memory_order_relaxed);
            timeSample_ = 0;
          }
        }
    }

    /// Decrement time base and timer value. This is used by PerfApi to undo effects of
    /// execute.
    void untickTime()
    {
      // The test bench will sometime disable auto-incrementing the timer.
      if (autoIncrementTimer_)
        {
          if (timeSample_) {
            timeSample_--;
            return;
          }
          timeSample_ = (URV(1) << timeDownSample_) * numHarts_ - 1;
          atomic_ref(time_).fetch_sub(1, std::memory_order_relaxed);
        }
    }

    // Adjust time base and timer value either forwards (positive diff) or
    // backwards (negative diff).  This is used by PerfApi.
    void adjustTime(int64_t diff) {
      if (not autoIncrementTimer_)
        return;
      // Closed form of diff tickTime()/untickTime() calls; PerfApi calls this twice per
      // execute with the in-flight tag distance. Exact only while timeSample_ < period.
      const uint64_t period = (URV(1) << timeDownSample_) * numHarts_;
      if (period == 0 or period > INT64_MAX or timeSample_ >= period)
        {
          if (diff >= 0)
            for (int64_t i = 0; i < diff; i++) tickTime();
          else
            for (int64_t i = 0; i < -diff; i++) untickTime();
          return;
        }
      const auto speriod = static_cast<int64_t>(period);
      const int64_t total = static_cast<int64_t>(timeSample_) + diff;
      int64_t q = total / speriod, r = total % speriod;
      if (r < 0)
        {
          r += speriod;
          --q;
        }
      timeSample_ = r;
      if (q != 0)
        atomic_ref(time_).fetch_add(static_cast<uint64_t>(q), std::memory_order_relaxed);
    }

    /// Return the data vector register number associated with the given ld/st element
    /// info.  We return the individual register and not the base register of a group.
    unsigned identifyDataRegister(const VecLdStInfo& info, const VecLdStElem& elem) const
    { return vecRegs_.identifyDataRegister(info, elem); }

    /// Report the number of executed and retired instruction count
    /// and the simulation rate.
    void reportInstsPerSec(uint64_t instCount, uint64_t retInstCount,
                           double elapsed, bool userStop);

    /// Return true if vector component currently has mask-agnostic policy.
    bool isVectorMaskAgnostic() const
    { return vecRegs_.isMaskAgnostic(); }

    /// Return true if vector component currently has tail-agnostic policy.
    bool isVectorTailAgnostic() const
    { return vecRegs_.isTailAgnostic(); }

    /// Print the instructions of the extensions in the ISA string.
    void printInstructions(FILE* file) const;

    /// Implement part of TIF protocol for writing the "tohost" magical location.
    template<typename STORE_TYPE>
    void handleStoreToHost(URV physAddr, STORE_TYPE value);

    /// Return the element size in bytes of the given instruction which must be a vector
    /// load/store.
    unsigned vecLdStElemSize(const DecodedInst& di) const;

    /// Return the element size in bytes of the index-vector of the given instruction
    /// which must be an indexed vector load/store.
    unsigned vecLdStIndexElemSize(const DecodedInst& di) const;

    Pma overridePmaWithPbmt(Pma pma, VirtMem::Pbmt pbmt) const
    {
      if (not pma.attributesToInt())
        return pma;
      if (pbmt == VirtMem::Pbmt::None or pbmt == VirtMem::Pbmt::Reserved)
        return pma;

      pma.disable(Pma::Attrib::Cacheable);
      if (not bbl_)
        pma.disable(Pma::Attrib::Rsrv);  // FIX : double check spec.

      if (pbmt == VirtMem::Pbmt::Nc)
        {
          if (bbl_)
            {
              // PMA supported atomic and reservability types are ignored under PBMT
              // (attribute.adoc L55); only the configuration decides.
              pma.disable(Pma::Attrib::Amo);
              pma.disable(Pma::Attrib::Rsrv);
              if (pmaManager().amoInNc())
                pma.enable(Pma::Attrib::Amo);
              if (pmaManager().rsrvInNc())
                pma.enable(Pma::Attrib::Rsrv);
            }
          else if (not pmaManager().amoInNc())
            pma.disable(Pma::Attrib::Amo);
          pma.enable(Pma::Attrib::Idempotent);
          pma.disable(Pma::Attrib::Io);
          pma.enable(Pma::Attrib::MisalOk);
        }
      else
        {
          if (bbl_)
            {
              // PMA supported atomic and reservability types are ignored under PBMT
              // (attribute.adoc L55); only the configuration decides.
              pma.disable(Pma::Attrib::Amo);
              pma.disable(Pma::Attrib::Rsrv);
              if (pmaManager().amoInIo())
                pma.enable(Pma::Attrib::Amo);
              if (pmaManager().rsrvInIo())
                pma.enable(Pma::Attrib::Rsrv);
            }
          else if (not pmaManager().amoInIo())
            pma.disable(Pma::Attrib::Amo);
          pma.disable(Pma::Attrib::Idempotent);
          pma.enable(Pma::Attrib::Io);
          pma.disable(Pma::Attrib::MisalOk);
          pma.enable(Pma::Attrib::MisalAccFault);
        }
      return pma;
    }

    /// Return MVIP-overriden interrupt pending.
    URV overrideWithMvip(URV ip) const
    { return csRegs_.overrideWithMvip(ip); }

    /// This is for the test-bench which in some run wants to take control over timer
    /// values.
    void autoIncrementTimer(bool flag)
    { autoIncrementTimer_ = flag; }

    void setLogLabelEnabled(bool enable) { logLabelEnabled_ = enable; }

    /// Print a record of the last executed instruction, in CSV format, to the given file.
    void printInstCsvTrace(const DecodedInst& di, FILE* out);

    /// Return the effective PMAs of the last executed instruction which must be
    /// ld/st. The second PMA is for the second part of a misaligned ld/st and will be
    /// empty (no access) if ld/st was not misaligned.
    void lastLdStPmas(Pma& pma1, Pma& pma2) const
    { pma1 = ldStPma1_; pma2 = ldStPma2_; }

    /// Return true if it is legal to execute a vector instruction: V extension is enabled
    /// and MSTATUS.VS is not OFF.
    bool isVecLegal() const
    { return isRvvOrRvzve() and isVecEnabled(); }

    /// Write the collected basic blocks if feature is configured.
    void dumpBasicBlocks();

    /// Mark instruction cache as coherent/non-coherent if flag is true/false.
    /// The fence.i becomes a no-op when the cache is coherent.
    void setCoherentIcache(bool flag)
    { coherentIcache_ = flag; }

    /// If flag is true, a page table walk does not set A/D in a NAPOT leaf PTE (or fault
    /// on it, if A/D are not hardware updated) when another PTE of the same NAPOT range
    /// already has them (see VirtMem).
    void setNapotAdFromAlias(bool flag)
    { virtMem_.setNapotAdFromAlias(flag); }

    /// Support early fetch of opcodes in MCM mode.
    bool mcmDecode(uint64_t tag, uint64_t addr, unsigned size)
    {
      if (steeEnabled_)
        addr = stee_.clearSecureBits(addr);

      assert(size == 2 or size == 4);

      auto iter = mcmOpcodes_.find(tag);
      if (iter != mcmOpcodes_.end())
        {
          auto& entry = iter->second;
          if (entry.addr_ == addr and entry.size_ == size)
            {
              // We allow refetch.
              if (size == 2)
                {
                  uint16_t opcode = 0;
                  memory_.read(addr, opcode);
                  fetchCache_->read<uint16_t>(addr, opcode);
                  entry.opcode_ = opcode;
                }
              else
                {
                  uint32_t opcode = 0;
                  memory_.read(addr, opcode);
                  fetchCache_->read<uint32_t>(addr, opcode);
                  entry.opcode_ = opcode;
                }
              return true;
            }

          if (entry.addr_ == addr or entry.size_ == 4)
            return false;

          entry.addr2_ = addr;
          entry.size2_ = size;

          uint16_t opcode = 0;
          memory_.readInst(addr, opcode);
          fetchCache_->read<uint16_t>(addr, opcode);

          entry.opcode2_ = opcode;
          return true;
        }

      McmOpcode entry;
      entry.addr_ = addr;
      entry.size_ = size;

      if (size == 2)
       {
          uint16_t opcode = 0;
          memory_.readInst(addr, opcode);
          fetchCache_->read<uint16_t>(addr, opcode);
          entry.opcode_ = opcode;
        }
      else
        {
          uint32_t opcode = 0;
          memory_.readInst(addr, opcode);
          fetchCache_->read<uint32_t>(addr, opcode);
          entry.opcode_ = opcode;
        }

      mcmOpcodes_[tag] = entry;
      return true;
    }

    /// Set the default physical memory attributes.
    void setDefaultPma(Pma pma)
    { pmaMgr_.setDefaultPma(pma); }

    /// Temporary.
    void enableBabylonPma(bool flag)
    { bbl_ = flag; pmaMgr_.enableBabylon(flag); }

    /// Return the number of bytes per vector register specified by the Zvl* extensions.
    /// If more tha one Zvl* extension is present rturn largest numer. If none, return 0.
    uint32_t isaVecBytesPerReg() const
    {
      if (isa_.isEnabled(RvExtension::Zvl1024b)) return 128;
      if (isa_.isEnabled(RvExtension::Zvl512b))  return 64;
      if (isa_.isEnabled(RvExtension::Zvl256b))  return 32;
      if (isa_.isEnabled(RvExtension::Zvl128b))  return 16;
      if (isa_.isEnabled(RvExtension::Zvl64b))   return 8;
      if (isa_.isEnabled(RvExtension::Zvl32b))   return 4;
      return 0;
    }

    /// Return true if PMPADDR/PMPCFG CSRs are configured correctly and
    /// false otherwise. In RV64, odd numbered PMPCFG CSRs are not valid:
    /// a warning is printed and such CSRs are marked not implemented.
    bool checkPmpCsrs();

    /// Return true if this hart is in machine (M) privilege.
    bool mPriv() const
    { return privMode_ == PrivilegeMode::Machine; }

    /// Return true if this hart machine is in supervisor (S, same as HS) privilege.
    bool sPriv() const
    { return privMode_ == PrivilegeMode::Supervisor and not virtMode_; }

    /// Return true if this hart is in user (U) privilege.
    bool uPriv() const
    { return privMode_ == PrivilegeMode::User and not virtMode_; }

    /// Return true if the machine is in virtual supervisor (VS) privilege.
    bool vsPriv() const
    { return privMode_ == PrivilegeMode::Supervisor and virtMode_; }

    /// Return true if the machine is in virtual user (VU) privilege.
    bool vuPriv() const
    { return privMode_ == PrivilegeMode::User and virtMode_; }

    /// Return true if this hart is in machine (M) privilege.
    bool mPriv() const
    { return privMode_ == PrivilegeMode::Machine; }

    /// Return true if this hart machine is in supervisor (S, same as HS) privilege.
    bool sPriv() const
    { return privMode_ == PrivilegeMode::Supervisor and not virtMode_; }

    /// Return true if this hart is in user (U) privilege.
    bool uPriv() const
    { return privMode_ == PrivilegeMode::User and not virtMode_; }

    /// Return true if the machine is in virtual supervisor (VS) privilege.
    bool vsPriv() const
    { return privMode_ == PrivilegeMode::Supervisor and virtMode_; }

    /// Return true if the machine is in virtual user (VU) privilege.
    bool vuPriv() const
    { return privMode_ == PrivilegeMode::User and virtMode_; }

  protected:

    /// Return true if data access (ld/st) of the given physical address is being done in
    /// debug mode and is exempted from PMP/PMA checks.
    bool exemptedDebugModeDataAcc(uint64_t pa) const
    { return inDebugParkLoop() and (isDebugModuleAddr(pa) or dmRelaxedPriv_); }

    /// Return true if the fetch from the given physical address is being done in debug
    /// mode and is exempted from PMP/PMA checks.
    bool exemptedDebugModeFetch(uint64_t pa) const
    { return inDebugParkLoop() and (isParkLoopAddr(pa) or dmRelaxedPriv_); }

    /// Support memory consistency model (MCM) instruction cache. Read 2 bytes from the
    /// given address (must be even) into inst. Return true on success.  Return false if
    /// the line of the given address is not in the cache.
    bool readInstFromFetchCache(uint64_t addr, uint16_t& inst)
    {
      auto tag = execCount_;
      uint32_t opcode = 0;
      if (getMcmFetchOpcode(tag, addr, sizeof(inst), opcode))
        {
          inst = opcode;
          if (mcmOpcodes_.size() > 50000)
            pruneMcmOpcodes(tag);
          return true;
        }
      return fetchCache_->read<uint16_t>(addr, inst);
    }

    /// Similar to previous method: 4-byte fetch. Address must be a multiple of 4.
    bool readInstFromFetchCache(uint64_t addr, uint32_t& inst)
    {
      auto tag = execCount_;
      if (getMcmFetchOpcode(tag, addr, sizeof(inst), inst))
        {
          if (mcmOpcodes_.size() > 50000)
            pruneMcmOpcodes(tag);
          return true;
        }
      return fetchCache_->read<uint32_t>(addr, inst);
    }

    /// Set opcode to the opcode fetched earlier by mcmDecode for the given isntruction
    /// tag returning true if found and false otherwise.
    bool getMcmFetchOpcode(uint64_t tag, uint64_t addr, unsigned size, uint32_t& opcode)
    {
      assert(size == 2 or size == 4);

      auto iter = mcmOpcodes_.find(tag);
      if (iter == mcmOpcodes_.end())
        return false;

      auto& entry = iter->second;
      if (size == entry.size_ and addr == entry.addr_)
        {
          opcode = entry.opcode_;
          return true;
        }

      if (size == entry.size2_ and addr == entry.addr2_)
        {
          opcode = entry.opcode2_;
          return true;
        }

      if (size == 2)
        {
          if (addr == entry.addr_)
            {
              opcode = entry.opcode_ & 0xffff;
              return true;
            }
          if (addr == entry.addr_ + 2)
            {
              opcode = (entry.opcode_ >> 16) & 0xffff;
              return true;
            }
        }

      // Caller requesting 4 bytes from a word aligned address. We have a compressed
      // instruction. This works as long as the caller uses only the compressed instr.
      if (isCompressedInst(entry.opcode_) and addr == entry.addr_)
        {
          opcode = entry.opcode_;
          return true;
        }

      return false;
    }

    /// Remove all opcode corresponding to instructions with tags smaller than the given
    /// tag.
    void pruneMcmOpcodes(uint64_t tag)
    {
      std::unordered_map<uint64_t, McmOpcode> kept;
      for (auto& [t, e] : mcmOpcodes_)
        {
          if (t >= tag)
            kept[t] = e;
        }
      std::swap(kept, mcmOpcodes_);
    }

    /// Called when semi-hosting is enabled and special slli instruction is seen.
    void startSemihostSeq(uint64_t pc)
    { semihostPcs_.push_back(pc); }

    /// Called to finish/discard a semi-hosting slli/ebrea/srai sequence.
    void endSemihostSeq()
    { if (not semihostPcs_.empty()) semihostPcs_.pop_back(); }

    /// Called from execSrai to check if the slli instruction is part of a semi-hosting
    /// sequence.
    bool isSemihostSlli(const DecodedInst* di)
    {
      return ( semihostOn_ and (not isCompressedInst(di->inst())) and di->op0() == 0 and
               di->op1() == 0 and di->op2() == 0x1f );
    }

    /// Called from execEbreak to see if the ebreak instruction is part of a semi-hosting
    /// sequence.
    bool isSemihostEbreak(const DecodedInst* di) const
    {
      if (isCompressedInst(di->inst()) or semihostPcs_.empty())
        return false;
      return currPc_ == semihostPcs_.back() + 4;
    }

    /// Called from execSrai to check if the srai instruction is part of a semi-hosting
    /// sequence.
    bool isSemihostSrai(const DecodedInst* di) const
    {
      if (isCompressedInst(di->inst()) or di->op0() != 0 or di->op1() != 0 or
          di->op2() != 0x7 or semihostPcs_.empty())
        return false;
      return currPc_ == semihostPcs_.back() + 8;
    }

    /// Called when privilege mode or virtual mode changes to apply mode filering to
    /// MCYCLE and MINSTRET.
    void applySpmcntrpmf();

    /// Return true if a trigger has tripped that would cause an ebreak exception or would
    /// cause debug mode to be entered.
    bool breakpOrEnterDebugTripped() const
    { return triggerTripped_ and csRegs_.triggers_.breakpOrEnterDebugTripped(); }

    /// Retun cached value of the mpp field of the mstatus CSR.
    PrivilegeMode mstatusMpp() const
    { return PrivilegeMode{mstatus_.bits_.MPP}; }

    /// Retun cached value of the mprv field of the mstatus CSR.
    bool mstatusMprv() const
    { return mstatus_.bits_.MPRV; }

    /// Provide MMU (virtMem_) the call-backs necessary to read/write memory and to check
    /// PMP.
    void setupVirtMemCallbacks();

    /// Enable the page-walk PTE cache only where it can be kept coherent: a single
    /// hart (the invalidation observer is bound to one hart). The MCM/perfApi
    /// store-commit path (Memory::poke) now fires the same observer as Memory::write,
    /// so out-of-order configs no longer need to disable the cache.
    void updatePteCacheActive()
    { virtMem_.setPteCacheActive(numHarts_ == 1); }

    /// Tie frequency updated CSRs to variables in this object for fast access.
    void tieCsrs();

    /// Return true if the NMIE bit of NMSTATUS overrides the effect of
    /// MSTATUS.MPRV. See Smrnmi section in RISCV privileged spec.
    bool nmieOverridesMprv() const
    {
      return (extensionIsEnabled(RvExtension::Smrnmi) and
	      MnstatusFields{csRegs_.peekMnstatus()}.bits_.NMIE == 0);
    }

    /// Return true if effects of MPRV are disabled because we are in debug mode
    /// and DCSR.MPRVEN is cleared.
    bool debugModeOverridesMprv() const
    {
      return debugMode_ and DcsrFields<URV>{csRegs_.peekDcsr()}.bits_.MPRVEN == 0;
    }

    /// Return the effective privilege mode: if MSTATUS.MPRV is set then it is the
    /// privilege mode in MSTATUS.MPP
    PrivilegeMode effectivePrivilege() const
    {
      PrivilegeMode pm = privilegeMode();
      if (mstatusMprv() and not nmieOverridesMprv())
	pm = mstatusMpp();
      return pm;
    }

    /// Read an item that may span 2 physical pages. If pa1 is the
    /// same as pa2 then the item is in one page: do a simple read. If
    /// pa1 is different from pa2, then the item crosses a page
    /// boundary: read the most sig bytes from pa1 and the remaining
    /// bytes from pa2. This assumes that PMP/PMA checks have already
    /// been done by the caller.
    template <typename LOAD_TYPE>
    void memRead(uint64_t pa1, uint64_t pa2, LOAD_TYPE& value)
    {
      if (pa1 == pa2)
        {
          bool mmr = pmaMgr_.getPma(pa1).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa1);
          bool ok = mmr? pmaMgr_.readRegister(pa1, value) : memory_.read(pa1, value);
          if (not ok)
            std::cerr << "Hart::memRead failed on pa" << std::hex << pa1 << std::dec << '\n';
          if (steeInsec1_)
            value = 0;
	  if (bigEnd_)
	    value = util::byteswap(value);
	  return;
        }
      unsigned size = sizeof(value);
      unsigned size1 = size - (pa1 & (size - 1));
      unsigned size2 = size - size1;

      value = 0;
      uint8_t byte = 0;
      unsigned destIx = 0;
      bool mmr = pmaMgr_.getPma(pa1).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa1);

      for (unsigned i = 0; i < size1; ++i, ++destIx, ++pa1)
        {
          bool ok = mmr? pmaMgr_.readRegister(pa1, byte) : memory_.read(pa1, byte);
          if (not ok)
            std::cerr << "Hart::memRead failed on pa" << std::hex << pa1 << std::dec << '\n';
          if (steeInsec1_)
            byte = 0;
          value |= LOAD_TYPE(byte) << 8*destIx;
        }

      mmr = pmaMgr_.getPma(pa2).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa2);

      for (unsigned i = 0; i < size2; ++i, ++destIx, ++pa2)
        {
          bool ok = mmr? pmaMgr_.readRegister(pa2, byte) : memory_.read(pa2, byte);
          if (not ok)
            std::cerr << "Hart::memRead failed on pa" << std::hex << pa2 << std::dec << '\n';
          if (steeInsec2_)
            byte = 0;
          value |= LOAD_TYPE(byte) << 8*destIx;
        }

      if (bigEnd_)
	value = util::byteswap(value);
    }

    /// Write an item that may span 2 physical pages. See memRead.
    template <typename STORE_TYPE>
    void memWrite(uint64_t pa1, uint64_t pa2, STORE_TYPE value)
    {
      if (bigEnd_)
	value = util::byteswap(value);

      if (pa1 == pa2)
	{
	  if (not steeInsec1_)
            {
              bool mmr = pmaMgr_.getPma(pa1).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa1);
              bool ok = mmr? pmaMgr_.writeRegister(pa1, value) : memory_.write(pa1, value);
              if (not ok)
                assert(0 && "Error: Assertion failed");
            }
	  return;
	}

      if constexpr (sizeof(STORE_TYPE) > 1)
	{
          unsigned size = sizeof(value);
          unsigned size1 = size - (pa1 & (size - 1));
          unsigned size2 = size - size1;

	  if (not steeInsec1_)
            {
              bool mmr = pmaMgr_.getPma(pa1).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa1);
              for (unsigned i = 0; i < size1; ++i, ++pa1, value >>= 8)
                {
                  uint8_t byte = value & 0xff;
                  bool ok = mmr? pmaMgr_.writeRegister(pa1, byte) : memory_.write(pa1, byte);
                  if (not ok)
                    assert(0 && "Error: Assertion failed");
                }
            }

	  if (not steeInsec2_)
            {
              bool mmr = pmaMgr_.getPma(pa2).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa2);
              for (unsigned i = 0; i < size2; ++i, ++pa2, value >>= 8)
                {
                  uint8_t byte = value & 0xff;
                  bool ok = mmr? pmaMgr_.writeRegister(pa2, byte) : memory_.write(pa2, byte);
                  if (not ok)
                    assert(0 && "Error: Assertion failed");
                }
            }
	}
    }

    /// Peek an item that may span 2 physical pages. See memRead.
    /// Unlike read, this will not access IO devices.
    template <typename LOAD_TYPE>
    void memPeek(uint64_t pa1, uint64_t pa2, LOAD_TYPE& value)
    {
      if (pa1 == pa2)
	{
          bool mmr = pmaMgr_.getPma(pa1).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa1);
          bool ok = mmr? pmaMgr_.readRegister(pa1, value) : memory_.peek(pa1, value);
          if (not ok)
            std::cerr << "Hart::memPeek failed on pa" << std::hex << pa1 << std::dec << '\n';
	  return;
	}
      unsigned size = sizeof(value);
      unsigned size1 = size - (pa1 & (size - 1));
      unsigned size2 = size - size1;

      value = 0;
      uint8_t byte = 0;
      unsigned destIx = 0;
      bool mmr = pmaMgr_.getPma(pa1).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa1);

      for (unsigned i = 0; i < size1; ++i, ++destIx, ++pa1)
        {
          bool ok = mmr? pmaMgr_.readRegister(pa1, byte) : memory_.peek(pa1, byte);
          if (not ok)
            std::cerr << "Hart::memPeek failed on pa" << std::hex << pa1 << std::dec << '\n';
	  value |= LOAD_TYPE(byte) << 8*destIx;
        }

      mmr = pmaMgr_.getPma(pa2).hasMemMappedReg() and pmaMgr_.isMemMappedReg(pa2);

      for (unsigned i = 0; i < size2; ++i, ++destIx, ++pa2)
        {
          bool ok = mmr? pmaMgr_.readRegister(pa2, byte) : memory_.peek(pa2, byte);
          if (not ok)
            std::cerr << "Hart::memPeek failed on pa" << std::hex << pa2 << std::dec << '\n';
          value |= LOAD_TYPE(byte) << 8*destIx;
        }
    }

    /// Get the data value for an out of order read (mcm or perfApi).
    bool getOooLoadValue(uint64_t va, uint64_t pa1, uint64_t pa2, unsigned size,
			 bool isVec, uint64_t& value, unsigned elemIx = 0,
			 unsigned field = 0);

    /// Helper to reset: reset floating point related structures.
    /// No-op if no  floating point extension is enabled.
    void resetFloat();

    /// Helper to reset.
    void resetVector();

    /// Called on reset or when the VTYPE CSR changes. Update the cached
    /// values in VecRegs corresponding to the fileds of VTYPE.
    void updateCachedVtype();

    // Make cached matrix (Zvt) engine parameters match the value of the MTYPE CSR.
    void updateCachedMtype();

    // Return true if FS field of mstatus is not off.
    bool isFpEnabled() const
    {
      auto fpOff = unsigned(FpStatus::Off);
      if (virtMode())
	return mstatus_.bits_.FS != fpOff and vsstatus_.bits_.FS != fpOff;
      return mstatus_.bits_.FS != fpOff;
    }

    // Return true if it is legal to execute a zfh instruction: f and zfh
    // extensions must be enabled and FS field of MSTATUS must not be
    // OFF.
    bool isZfhLegal() const
    { return isRvf() and isRvzfh() and isFpEnabled(); }

    // Return true if it is legal to execute a zfhmin instruction: f and zfhmin
    // extensions must be enabled and FS field of MSTATUS must not be
    // OFF.
    bool isZfhminLegal() const
    { return isRvf() and (isRvzfhmin() or isRvzfh()) and isFpEnabled(); }

    // Return true if it is legal to execute a zvfh (float16) instruction: f, v, and zvfh
    // extensions must be enabled and FS field of MSTATUS must not be OFF.
    bool isZvfhLegal() const
    {
      return ( isRvf() and isRvvOrRvzve() and isRvzvfh() and isFpEnabled()
               and not vecRegs_.altfmt() );
    }

    /// Return true if it is legal to execute a half-precision (either bfloat16 if
    /// VTYPE.ALTFMT or float16 if not) instruction.
    bool isHalfFpLegal() const
    {
      bool extEnabled = vecRegs_.altfmt() ? isRvzvfbfa() : isRvzvfh();
      return isRvf() and isRvvOrRvzve() and isFpEnabled() and extEnabled;
    }

    // Return true if it is legal to execute a zfhmin instruction: f,
    // v, and zvfhmin extensions must be enabled and FS field of
    // MSTATUS must not be OFF.
    bool isZvfhminLegal() const
    { return isRvf() and isRvvOrRvzve() and (isRvzvfhmin() or isRvzvfh()) and isFpEnabled(); }

    // Return true if it is legal to execute a zfhmin instruction: f and zfhmin
    // extensions must be enabled and FS field of MSTATUS must not be
    // OFF.
    bool isZfbfminLegal() const
    { return isRvf() and isRvzfbfmin() and isFpEnabled(); }

    // Return true if it is legal to execute a zvfbfmin instruction: f,
    // v, and zvfbfmin extensions must be enabled and FS field of
    // MSTATUS must not be OFF.
    bool isZvfbfminLegal() const
    { return isRvf() and isRvvOrRvzve() and isRvzvfbfmin() and isFpEnabled(); }

    // Return true if it is legal to execute a zvfbfwma instruction: f,
    // v, and zvfbfwma extensions must be enabled and FS field of
    // MSTATUS must not be OFF.
    bool isZvfbfwmaLegal() const
    { return isRvf() and isRvvOrRvzve() and isRvzvfbfwma() and isFpEnabled(); }

    // Return true if it is legal to execute an FP instruction: F extension must
    // be enabled and FS field of MSTATUS must not be OFF.
    bool isFpLegal() const
    { return isRvf() and isFpEnabled(); }

    // Return true if it is legal to execute a double precision
    // floating point instruction: D extension must be enabled and FS
    // field of MSTATUS must not be OFF.
    bool isDpLegal() const
    { return isRvd() and isFpEnabled(); }

    // Set the FS field of mstatus to the given value.
    void setFpStatus(FpStatus value);

    // Mark FS field of mstatus as dirty.
    void markFsDirty();

    void markFsDirtyWithoutFlags()
    {
      if (fsDirtyWithoutFlags_)
        markFsDirty();
    }

    // Return true if VS field of mstatus is not off.
    bool isVecEnabled() const
    {
      auto vecOff = unsigned(VecStatus::Off);
      if (virtMode())
	return mstatus_.bits_.VS != vecOff and vsstatus_.bits_.VS != vecOff;
      return mstatus_.bits_.VS != vecOff;
    }

    // Set the VS field of MSTATUS to the given value.
    void setVecStatus(VecStatus value);

    // Mark VS field of MSTATUS as dirty.
    void markVsDirty()
    {
#ifndef FAST_SLOPPY
      setVecStatus(VecStatus::Dirty);
#endif
    }

    // Set the MS field of MSTATUS to the given value.
    void setMatStatus(MatStatus value);

    // Return true if MS field of mstatus (and of vsstatus in virtual mode) is not off.
    bool isMatEnabled() const
    {
      auto off = unsigned(MatStatus::Off);
      if (virtMode())
	return mstatus_.bits_.MS != off and vsstatus_.bits_.MS != off;
      return mstatus_.bits_.MS != off;
    }

    // Mark MS fields of MSTATUS as dirty.
    void markMsDirty()
    {
      setMatStatus(MatStatus::Dirty);
    }

    // Similar to isVecLegal but also saves copy of vstart ahead of
    // execution to use for logging/tracing after execution.
    bool preVecExec()
    {
      vecRegs_.setLastVstart(csRegs_.peekVstart());
      return isVecLegal();
    }

    // We avoid the cost of locating MSTATUS in the CSRs register file
    // by caching its value in this class. We do this whenever MSTATUS
    // is written/poked.
    void updateCachedMstatus();

    // We avoid the cost of locating VSSTATUS in the CSRs register file
    // by caching its value in this class. We do this whenever VSSTATUS
    // is written/poked.
    void updateCachedVsstatus();

    /// Update cached MSTATUS if non-virtual and VSSTATUS if virtual.
    void updateCachedSstatus()
    {
      if (virtMode())
	updateCachedVsstatus();
      else
	updateCachedMstatus();
    }

    // We avoid the cost of locating HSTATUS in the CSRs register file
    // by caching its value in this class. We do this whenever HSTATUS
    // is written/poked.
    void updateCachedHstatus();

    /// Update cached HVICTL
    void updateCachedHvictl()
    {
      URV val = csRegs_.peekHvictl();
      hvictl_.value_ = val;
    }

    /// Write the cached value of MSTATUS (or MSTATUS/MSTATUSH) into the CSR.
    void writeMstatus();

    /// Update big endian mode.
    void updateBigEndian();

    /// Helper to reset: Enable/disable extensions based on the bits
    /// of the MISA CSR.
    void processExtensions(bool verbose = true);

    /// Simulate a periodic external timer interrupt: Count-down the
    /// periodic counter. Return true if counter reaches zero (and
    /// keep returning true thereafter until timer interrupt is taken).
    /// If counter reaches zero, it is reset to its initial value.
    bool doAlarmCountdown();

    /// Return the 8-bit content of the pmpconfig register
    /// corresponding to the given pmp entry (0 to 15). Return 0 if
    /// entry is out of bounds or if the corresponding pmpconfig
    /// register is not defined.
    unsigned getPmpConfig(unsigned pmpIx);

    /// Update the physical memory protection manager. This is called
    /// on reset or whenever a pmp address/config register is updated.
    void updateMemoryProtection();

    /// Update the address translation manager. This is called on
    /// reset or whenever the supervisor address translation register
    /// (SATP) is updated.
    void updateAddressTranslation();

    /// Helper to run method: Run until toHost is written or until
    /// exit is called.
    bool simpleRun();

    /// Helper to simpleRun method when an instruction count limit is
    /// present.
    bool simpleRunWithLimit();

    /// Helper to simpleRun method when no instruction count limit is
    /// present.
    bool simpleRunNoLimit();

    /// Helper to decode. Used for compressed instructions.
    const InstEntry& decode16(uint16_t inst, uint32_t& op0, uint32_t& op1,
			      uint32_t& op2);

    /// Return the effective rounding mode for the currently executing
    /// floating point instruction.
    RoundingMode effectiveRoundingMode(unsigned instMode);

    /// Update the accrued floating point bits in the FCSR
    /// register. No-op if a trigger has tripped.
    void updateAccruedFpBits();

    /// Set the flags field in FCSR to the least sig 5 bits of the
    /// given value
    void setFpFlags(unsigned value)
    {
      csRegs_.regs_.at(unsigned(CsrNumber::FCSR)).setPrev(fcsrValue_);
      recordCsrWrite(CsrNumber::FCSR);
      FcsrFields fields{fcsrValue_};
      fields.bits_.FFLAGS = value;
      fcsrValue_ = fields.value_;
    }

    /// Set the rounding-mode field in FCSR to the least sig 3 bits of
    /// the given value
    void setFpRoundingMode(unsigned value)
    {
      csRegs_.regs_.at(unsigned(CsrNumber::FCSR)).setPrev(fcsrValue_);
      recordCsrWrite(CsrNumber::FCSR);
      FcsrFields fields{fcsrValue_};
      fields.bits_.FRM = value;
      fcsrValue_ = fields.value_;
    }

    /// Return the rounding mode in FCSR.
    RoundingMode getFpRoundingMode() const
    { 
      unsigned frm = FcsrFields{fcsrValue_}.bits_.FRM;
      return RoundingMode(frm);
    }

    /// Return the flags in FCSR.
    uint32_t getFpFlags() const
    {
      return FcsrFields{fcsrValue_}.bits_.FFLAGS;
    }

    /// Intended to be called from within the checkRoundingMode<size>
    /// functions; return true if the instruction rounding mode is valid,
    /// and false otherwise.
    bool checkRoundingModeCommon(const DecodedInst* di);

    /// Preamble to single precision instruction execution: If F
    /// extension is not enabled or if the instruction rounding mode
    /// is not valid returning, the take an illegal-instruction
    /// exception returning false; otherwise, return true.
    bool checkRoundingModeSp(const DecodedInst* di);

    /// Similar to checkRoundingModeSp but for for half-precision (zfh
    /// extension) instructions.
    bool checkRoundingModeHp(const DecodedInst* di);

    /// Similar to checkRoundingModeHp but laxer: legal when either zfh
    /// or zfhmin extension is enabled.
    bool checkRoundingModeHpmin(const DecodedInst* di);

    /// Similar to checkRoundingModeSp but for for double-precision (D
    /// extension) instructions.
    bool checkRoundingModeDp(const DecodedInst* di);

    /// Similar to checkRoundingModeSp but for for bfloat16 (zfbfmin
    /// extension) instructions.
    bool checkRoundingModeBf16(const DecodedInst* di);

    /// Record the destination register and corresponding value (prior
    /// to execution) for a div/rem instruction. This is so we
    /// can undo such instruction on behalf of the test-bench.
    void recordDivInst(unsigned rd, URV value);

    // We have to undo an instruction execute when there is an instruction trigger. If
    // there is an instruction trigger, a higher priority exception trigger may exist (such as a
    // load/store exception) or it may need chaining so we execute the instruction to determine this.
    // In this case, we have to restore the original value if a trigger does fire. We never
    // commit load/store values if a trigger is fired (so no need to restore here).
    void undoForTrigger();

    /// Return true if configuration would allow reentrant behavior for breakpoints.
    bool isBreakpInterruptEnabled() const
    {
      if (mPriv())
        return mstatus_.bits_.MIE;

      URV medeleg = 0, hedeleg = 0;
      if (peekCsr(CsrNumber::MEDELEG, medeleg))
        medeleg &= (1 << URV(ExceptionCause::BREAKP));
      if (sPriv())
        return medeleg? mstatus_.bits_.SIE : true;

      if (peekCsr(CsrNumber::HEDELEG, hedeleg))
        hedeleg &= (1 << URV(ExceptionCause::BREAKP));
      if (vsPriv())
        return (medeleg & hedeleg)? vsstatus_.bits_.SIE : true;

      return true; // Never reentrant in user mode.
    }

    /// Based on current trigger configurations, either take an exception or we enter
    /// debug mode or both. Return true if we enter debug mode (with or without
    /// exception). If we take an exception epc goes into the MEPC/SEPC/... CSR and info
    /// goes into the MTVAL/STVAL/... CSR. The instrTag parameter is used to annotate the
    /// instruction recorded in the log file (if logging is enabled).
    bool takeTriggerAction(FILE* traceFile, URV epc, URV info,
			   uint64_t instrTag, const DecodedInst* di);

    /// Helper to load methods: Initiate an exception with the given
    /// cause and data address.
    void initiateLoadException(const DecodedInst* di, ExceptionCause cause, URV addr1, uint64_t addr2 = 0);

    /// Helper to store methods: Initiate an exception with the given
    /// cause and data address.
    void initiateStoreException(const DecodedInst* di, ExceptionCause cause, URV addr1, uint64_t addr2 = 0);

    /// Helper to lb, lh, lw and ld. Load type should be int_8, int16_t
    /// etc... for signed byte, halfword etc... and uint8_t, uint16_t
    /// etc... for lbu, lhu, etc...
    /// Return true if the load is successful. Return false if an exception
    /// or a trigger is encountered. On success, loaded value (sign extended for
    /// signed type) is placed in value. Updating the destination register is
    /// the responsibility of the caller. The hyper flag should be set to true
    /// for hypervisor load/store instruction to select 2-stage address
    /// translation.
    template<typename LOAD_TYPE>
    bool load(const DecodedInst* di, uint64_t virtAddr, uint64_t& value);

    /// For use by performance model.
    template<typename LOAD_TYPE>
    bool fastLoad(const DecodedInst* di, uint64_t virtAddr, uint64_t& value);

    /// Helper to load method: Return possible load exception (without
    /// taking any exception). If supervisor mode is enabled, and
    /// address translation is successful, then addr1 is changed to
    /// the translated physical address and addr2 to the physical
    /// address of the subsequent page in the case of page-crossing
    /// access. If there is an exception, the addr1 is set to the
    /// virtual address causing the trap. If no address translation or
    /// no page crossing, then addr2 will be equal to addr1. The hyper
    /// flags must be true if this is called on behalf of the hypervisor
    /// load/store instructions (e.g. hlv.b).
    ///
    /// Param amo should be set if the msialigned-atomicity-granule should
    /// be considered: this is true for the AMO, and the Zalasr extensions.
    ///
    /// Param moreFields should be set for a field of a vector segment load that is not
    /// the last field of its segment: all the fields of a segment share the element
    /// index, so an injected exception whose address is not in the cache line of this
    /// field is left for a later field.
    ExceptionCause determineLoadException(uint64_t& addr1, uint64_t& addr2,
                                          uint64_t& gaddr1, uint64_t& gaddr2,
					  unsigned ldSize, bool hyper,
                                          bool amo = false, bool isLr = false,
                                          unsigned elemIx = 0,
                                          bool moreFields = false);

    /// Helper to load method. Vaddr is the virtual address. Paddr1 is the physical
    /// address.  Paddr2 is identical to paddr1 for non-page-crossing loads; otherwise, it
    /// is the physical address on the other page.
    template<typename LOAD_TYPE>
    bool readForLoad(const DecodedInst* di, uint64_t vaddr, uint64_t paddr1,
		     uint64_t paddr2, uint64_t& data, unsigned elemIx = 0,
		     unsigned field = 0);

    /// Helper to the cache block operation (cbo) instructions.
    ExceptionCause determineCboException(uint64_t& addr, uint64_t& gpa, uint64_t& pa,
					 bool isZero);

    /// Helper to the cache block operation (cbo) instructions: Match the store-address
    /// triggers against the cache block holding the given pointer-masked address. Return
    /// true if a trigger tripped with a breakpoint or enter-debug action.
    bool cboTriggerTripped(uint64_t pmva);

    /// Helper to the shadow-stack instructions: check an access of the given size at the
    /// given virtual address, which is a load for Read, a store for Write and both for
    /// AmoSwap. Return true, with addr set to the physical address, if the access may
    /// proceed. Return false if an exception is taken or a breakpoint or enter-debug
    /// trigger trips. If storeVal is not null, also check the store-data triggers
    /// against the value it points to.
    bool ssAccessAllowed(const DecodedInst* di, uint64_t& addr, uint64_t size,
                         Pma::Attrib attrib, const URV* storeVal = nullptr);

    /// Helper to ssAccessAllowed: return the exception of a shadow-stack access at the
    /// given pointer-masked virtual address, setting addr to the physical address.
    ExceptionCause determineSsException(uint64_t& addr, uint64_t& gpa, uint64_t size,
                                        Pma::Attrib attrib);

    /// Helper to sb, sh, sw ... Sore type should be uint8_t, uint16_t
    /// etc... for sb, sh, etc...
    /// Return true if store is successful. Return false if an
    /// exception or a trigger is encountered. The hyper flag should
    /// be set to true for hypervisor load/store instruction to select
    /// 2-stage address translation.
    template<typename STORE_TYPE>
    bool store(const DecodedInst* di, URV addr, STORE_TYPE value, bool amoLock = true);

    /// Helper to the pair CAS instructions (amocas.d on RV32, amocas.q on RV64) which write
    /// two STORE_TYPE halves at addr and addr + sizeof(STORE_TYPE) as one atomic access.
    /// Evaluate the store address/data triggers of both halves before either one is
    /// written so that a trigger cannot fire with memory half updated. Return true if a
    /// trigger tripped, in which case nothing must be written.
    template<typename STORE_TYPE>
    bool pairStoreTriggerTripped(const DecodedInst* di, URV addr, STORE_TYPE lowVal,
                                 STORE_TYPE highVal);

    /// For use by performance model.
    template<typename STORE_TYPE>
    bool fastStore(const DecodedInst* di, uint64_t addr, STORE_TYPE value);

    /// Helper to store method: Return possible exception (without
    /// taking any exception). Update stored value by doing memory
    /// mapped register masking.
    ExceptionCause determineStoreException(uint64_t& addr1, uint64_t& addr2,
                                           uint64_t& gaddr1, uint64_t& gaddr2,
					   unsigned stSize, bool hyper, bool amo = false,
                                           bool isSc = false,
                                           unsigned elemIx = 0, bool moreFields = false);

    /// Helper to store method. Vaddr is the virtual address. Paddr1 is the physical
    /// address.  Paddr2 is identical to paddr1 for non-page-crossing sores; otherwise, it
    /// is the physical address on the other page.
    template<typename STORE_TYPE>
    bool writeForStore(uint64_t vaddr, uint64_t paddr1, uint64_t paddr2, STORE_TYPE data);

    /// Helper to execLr. Load type must be int32_t, or int64_t.  Return true if
    /// instruction is successful. Return false if an exception occurs or a trigger is
    /// tripped. If successful, physAddr is set to the result of the virtual to physical
    /// translation of the referenced memory address. Note that this not make the
    /// reservation, that should be done by the caller.
    template<typename LOAD_TYPE>
    bool loadReserve(const DecodedInst* di, uint32_t rd, uint32_t rs1);

    /// Helper to execSc (store conditional) and execSd.rl/execSw.rl/execSh.rl/Sb.rl
    /// (store release). Store type must be an unsigned interger.  Return true if store is
    /// successful. Return false otherwise (exception or trigger or condition failed).
    template<typename STORE_TYPE>
    bool storeCondRel(const DecodedInst* di, URV addr, STORE_TYPE value);

    /// Helper to the hypervisor load instructions.
    template<typename LOAD_TYPE>
    void hyperLoad(const DecodedInst* di);

    /// Helper to the hypervisor store instructions.
    template<typename LOAD_TYPE>
    void hyperStore(const DecodedInst* di);

    /// Helper for IMSIC csr accesses. Return true if access of the given csr would raise
    /// virtual or illegal instruction exception and false otherwise.
    bool imsicTrap(const DecodedInst* di, CsrNumber csr, bool virtMode);

    /// Return true if csr is an sireg* accessed from VS-mode (really a vsireg*) while
    /// vsiselect designates a register that is inaccessible at VS level: a failed access
    /// then raises a virtual-instruction exception whatever the HS-level siselect holds
    /// (AIA CSRs.adoc, vsireg-vsireg6 with vsiselect 0x30-0x3F and 0x70-0xFF).
    bool vsSiregInaccessible(CsrNumber csr) const;

    /// If csr is *topei or *ireg and this hart has an IMSIC, return a lock held on the
    /// IMSIC so that the read and the write of a CSR instruction are atomic with respect
    /// to MSI writes from other harts. Otherwise return an empty lock.
    std::unique_lock<TT_IMSIC::Imsic> imsicCsrLock(CsrNumber csr)
    {
      using CN = CsrNumber;
      if (imsic_ and (csr == CN::MTOPEI or csr == CN::STOPEI or csr == CN::VSTOPEI or
                      isIregCsr(csr)))
        return std::unique_lock(*imsic_);
      return {};
    }

    /// Helper to CSR instructions: release the IMSIC lock taken by imsicCsrLock (if any)
    /// and invoke the post-CSR-instruction callback. The callback runs without the lock
    /// so that it cannot deadlock against another hart sending an MSI to this hart.
    void finishCsrInst(CsrNumber csr, std::unique_lock<TT_IMSIC::Imsic>& imsicLock)
    {
      if (imsicLock.owns_lock())
        imsicLock.unlock();
      if (postCsrInst_)
        postCsrInst_(hartIx_, csr);
    }

    /// Helper to CSR instructions: return true if given CSR is writebale in the given
    /// privielge level and virtual (V) mode and false otherwise.
    bool isCsrWriteable(CsrNumber csr, PrivilegeMode mode, bool virtMode) const;

    /// Return the CSR that a write to the given CSR reaches: through Smcdeleg, the
    /// counter state a non-virtual sireg* reaches at the current SISELECT value (see
    /// CsRegs::counterDelegTarget), otherwise the given CSR.
    CsrNumber csrWriteTarget(CsrNumber csr, bool virtMode) const;

    /// Helper to CSR instructions: Write csr and integer register if csr is writeable.
    void doCsrWrite(const DecodedInst* di, CsrNumber csr, URV csrVal,
                    unsigned intReg, URV intRegVal);

    /// Helper to CSR set/clear instructions: Write csr and integer register if csr is
    /// writeable. The scMask is the mask to be set/cleared.
    void doCsrScWrite(const DecodedInst* di, CsrNumber csrn, URV csrVal,
                      URV scMask, unsigned intReg, URV intVal);

    /// Helper to CSR instructions: Read CSR register returning true on success and false
    /// on failure (CSR does not exist or is not accessible). The isWrite flags should be
    /// set to true if doCsrRead is called from a CSR instruction that would write the CSR
    /// register when the read is successful.
    bool doCsrRead(const DecodedInst* di, CsrNumber csr, bool isWrite, URV& csrVal);

    /// Helper to doCsrWrite/doCsrRead.
    bool checkCsrAccess(const DecodedInst* di, CsrNumber csr, bool isWrite);

    /// This is called after a csr is written/poked to update the
    /// procerssor state as a side effect to the csr change.
    void postCsrUpdate(CsrNumber csr, URV val, URV lastVal);

    /// Return true if one or more load-address/store-address trigger has a hit on the
    /// given address and given timing (before/after). Set the hit bit of all the triggers
    /// that trip. For pointer masking, addr should already be masked.
    bool ldStAddrTriggerHit(URV addr, unsigned size, TriggerTiming t, bool isLoad)
    { return ldStAddrTriggerHit(addr, size, t, isLoad, not isLoad); }

    /// Same as above for an access that is a load if isLoad is true and a store if
    /// isStore is true. An AMO is both. If a chain raising a breakpoint fires, set
    /// ldStFaultAddr_ to the address its breakpoint reports in xtval: the address that
    /// fired it, or addr with address_triggers_report_ea.
    bool ldStAddrTriggerHit(URV addr, unsigned size, TriggerTiming t, bool isLoad,
                            bool isStore)
    {
      if (lastDm_)
        return false;   // Triggers do not match/fire in debug mode.

      URV hitAddr = addr;
      bool hit = csRegs_.ldStAddrTriggerHit(addr, size, t, isLoad, isStore, privilegeMode(),
                                            virtMode(), isBreakpInterruptEnabled(), hitAddr);
      if (hit)
        {
          triggerTripped_ = ldStTriggerTripped_ = true;
          if (csRegs_.hasBreakpTripped())
            ldStFaultAddr_ = addrTrigsReportEa_ ? addr : hitAddr;
        }
      return hit;
    }

    /// Return true if one or more load-address/store-address trigger has a hit on the
    /// given data value of an access of the given size (in bytes) and given timing
    /// (before/after). Set the hit bit of all the triggers that trip.
    bool ldStDataTriggerHit(URV value, unsigned size, TriggerTiming t, bool isLoad)
    {
      if (lastDm_)
        return false;   // Triggers do not match/fire in debug mode.
      bool hit = csRegs_.ldStDataTriggerHit(value, size, t, isLoad, privilegeMode(), virtMode(),
                                            isBreakpInterruptEnabled());
      if (hit)
        triggerTripped_ = ldStTriggerTripped_ = true;
      return hit;
    }

    /// Return true if one or more execution trigger has a hit on the given address and
    /// given timing (before/after). Set the hit bit of all the triggers that trip. Set
    /// ldStFaultAddr_ as ldStAddrTriggerHit does.
    bool instAddrTriggerHit(URV addr, unsigned size, TriggerTiming t)
    {
      if (lastDm_)
        return false;   // Triggers do not match/fire in debug mode.

      URV hitAddr = addr;
      auto hit = csRegs_.instAddrTriggerHit(addr, size, t, privilegeMode(), virtMode(),
                                            isBreakpInterruptEnabled(), hitAddr);
      if (hit)
        {
          triggerTripped_ = true;
          if (csRegs_.hasBreakpTripped())
            ldStFaultAddr_ = addrTrigsReportEa_ ? addr : hitAddr;
        }
      return hit;
    }

    /// Return true if one or more execution trigger has a hit on the given opcode value
    /// and given timing (before/after). Set the hit bit of all the triggers that trip.
    bool instOpcodeTriggerHit(URV opcode, TriggerTiming t)
    {
      auto hit = csRegs_.instOpcodeTriggerHit(opcode, t, privilegeMode(), virtMode(),
                                              isBreakpInterruptEnabled());
      triggerTripped_ = triggerTripped_ or hit;
      return hit;
    }

    /// Make all active icount triggers count down if possible marking pending
    /// the ones that reach zero. We use last values because privMode/virtMode may
    /// be modified by execution and we can't decrement icount before the instruction
    /// because tdata1 may be read. Re-entrancy detection using option 1 in the spec
    /// has unspecified behavior when relevant CSRs are modified.
    void evaluateIcountTrigger(bool skipModified = true)
    {
      if (lastDm_)
        return;    // Triggers do not match/fire in debug mode.
      csRegs_.evaluateIcountTrigger(lastPriv_, lastVirt_, lastBreakpInterruptEnabled_,
                                    skipModified);
    }

    /// Return true if a pending icount trigger can fire clearing its pending status.
    bool icountTriggerFired()
    {
      if (lastDm_)
        return false;    // Triggers do not match/fire in debug mode.
      bool tripped = csRegs_.icountTriggerFired(privilegeMode(), virtMode(),
                                                isBreakpInterruptEnabled());
      triggerTripped_ = triggerTripped_ or tripped;
      return tripped;
    }

    /// Return true if this hart has one or more active debug triggers.
    bool hasActiveTrigger() const
    { return activeTrig_; }

    /// Return true if this hart has one or more active debug instruction (execute)
    /// triggers.
    bool hasActiveInstTrigger() const
    { return activeInstTrig_; }

    /// Recompute activeTrig_ and activeInstTrig_. Call after any change to sdtrigOn_ or
    /// debugMode_, and after any change, outside postCsrUpdate, that can change whether a
    /// trigger is enabled or is an execute trigger.
    void updateCachedTriggerState()
    {
      bool on = sdtrigOn_ and not debugMode_;
      activeTrig_ =  on and  csRegs_.hasActiveTrigger();
      activeInstTrig_ = on and csRegs_.hasActiveInstTrigger();
    }

    /// Collect instruction stats (for instruction profile and/or
    /// performance monitors).
    void accumulateInstructionStats(const DecodedInst&);

    /// Collect exception/interrupt stats of a trap with the given cause, as written to
    /// a cause register (most significant bit set for an interrupt).
    void accumulateTrapStats(URV cause);

    /// Update performance counters: Enabled counters tick up
    /// according to the events associated with the most recent
    /// retired instruction.
    void updatePerformanceCounters(const DecodedInst& di);

    // For CSR instruction we need to let the counters count before
    // letting CSR instruction write. Consequently we update the
    // counters from within the code executing the CSR instruction
    // using this method.
    void updatePerformanceCountersForCsr(const DecodedInst& di);

    /// Fetch an instruction from the given virtual address. Return
    /// true on success. Return false on fail (in which case an
    /// exception is initiated). If successful set pysAddr to the
    /// physical address corresponding to the given virtual address.
    bool fetchInst(URV virAddr, uint64_t& physAddr, uint32_t& instr);

    /// Helper to the run methods: Fetch an instruction taking debug triggers
    /// into consideration. Return true if successful. Return false if
    /// instruction fetch fails (an exception is signaled in that case) or if a
    /// trigger fires before the instruction executes.
    bool fetchInstWithTrigger(URV addr, uint64_t& physAddr, uint32_t& inst,
			      FILE* trace);

    /// Write trace information about the given instruction to the
    /// given file. This is assumed to be called after instruction
    /// execution. Tag is the record tag (the retired instruction
    /// count after instruction is executed). Tmp is a temporary
    /// string (for performance).
    void printDecodedInstTrace(const DecodedInst& di, uint64_t tag, std::string& tmp,
                               FILE* out);

    /// Variant of the preceding method for cases where the trace is printed before
    /// decode. If the instruction is not available then a zero (illegal) value is
    /// required. Ppc is the physical pc and should be set to the virtual pc if no
    /// translation of if translation fails.
    void printInstTrace(uint32_t instruction, uint64_t tag, uint64_t ppc, std::string& tmp,
			FILE* out);

    /// Start a synchronous exceptions.
    void initiateException(ExceptionCause cause, URV pc, URV info, uint64_t info2 = 0,
			   const DecodedInst* di = nullptr);

    /// Start an asynchronous exception (interrupt).
    void initiateInterrupt(InterruptCause cause, PrivilegeMode nextMode,
                           bool nextVirt, URV pc, bool hvi);

    /// Start a non-maskable interrupt. Return true if successful. Return false
    /// if Smrnmi and nmis are disabled. With isDoubleTrap, deliver to the RNMI handler
    /// the unexpected trap of the given cause, an interrupt if "interrupt" is true and an
    /// exception otherwise (Smdbltrp).
    bool initiateNmi(URV cause, URV pc, bool isDoubleTrap = false, bool interrupt = true);

    /// Put this hart in the critical-error state (Smdbltrp), or keep it there, with the
    /// pc at the given value and no other state changed. Enter Debug Mode with cause 7
    /// if dcsr.cetrig is set, and otherwise throw the critical-error stop.
    void enterCriticalError(URV pc);

    /// interrupts without considering the delegation registers.
    void undelegatedInterrupt(URV cause, URV pcToSave, URV nextPc);

    /// If a non-maskable-interrupt is pending take it. If an external
    /// interrupt is pending and interrupts are enabled, then take
    /// it. Return true if an nmi or an interrupt is taken and false
    /// otherwise.
    bool processExternalInterrupt(FILE* traceFile, std::string& insStr);

    /// Helper to processExternaInterrupt. Return true if an NMI is taken.
    bool processNmi(FILE* traceFile, std::string& instStr);

    /// Return true if there is a hypervisor injected interrupt through
    /// hvictl.
    bool hasHvi() const
    { return (hvictl_.bits_.IID != 9) or (hvictl_.bits_.IPRIO != 0); }

    /// Pokes mip with appropriate timer interrupts depending on timecmp and
    /// time values.
    void processTimerInterrupt();

    /// Helper to FP execution: Or the given flags values to FCSR
    /// recording a write. No-op if a trigger has already tripped.
    void orFcsrFlags(FpFlags value);

    /// Execute decoded instruction. Branch/jump instructions will
    /// modify pc_.
    void execute(const DecodedInst* di);

    /// Helper to disassembleInst32: Disassemble instructions
    /// associated with opcode 1010011.
    void disassembleFp(uint32_t inst, std::ostream& stream);

    /// Change machine state and program counter in reaction to an
    /// exception or an interrupt. Given pc is the program counter to
    /// save (address of instruction causing the asynchronous
    /// exception or the instruction to resume after asynchronous
    /// exception is handled). The info and info2 value holds additional
    /// information about an exception. vsLevel marks a VS-level interrupt, given by its
    /// VS-level cause, that VS-mode sees with its S-level cause.
    void initiateTrap(const DecodedInst* di, bool interrupt, URV cause,
                      PrivilegeMode nextMode, bool nextVirt,
                      URV pcToSave, URV info, uint64_t info2 = 0,
                      bool vsLevel = false);

    /// Helper to initiateTrap supporting ACLIC table vectored mode. Called when
    /// MTVEC/STVEC mode is table-vectored (3) to determine the interrupt handler PC.
    /// Return true if the trap address is computed/fetched successfully placing its value
    /// in nextPc. Return true if ACLIC does not apply leaving nextPc unmodified. Return
    /// false if a trap is encountered leaving nextPc unmodified.
    ///
    /// Parameters:
    ///   base:     base PC from MTVEC/STVEC (xTVEC value with least sig 2 bits cleared).
    ///   interupt: true if trap is for a trap, false if for an exception.
    ///   cause:    trap cause (most sig bit is already cleared if interrupt).
    ///   origMode: privilege mode of the trapped instruction.
    ///   nextMode: privilege mode receiving the trap.
    ///   nextVirt: virtual mode receiving the trap (true for VS).
    ///   origPc:   PC of trapper instruction.
    ///   nextPc:   non-ACLIC trap handler PC on entry.
    bool getTableVectoredTrapPc(URV base, bool interrupt, URV cause,
                                PrivilegeMode origMode, PrivilegeMode nextMode, bool nextVirt,
                                URV origPc, URV& nextPc);

    /// Helper to intiate trap that supports ACLIC Smip/Ssip extensions by partiall saving
    /// the interrupted contex (register a0 to a5) on the interrupted context
    /// stack. Return true if successful or not applicable. Return false if a trap is
    /// encoutered while saving the context.
    bool aclicSaveContext(PrivilegeMode origMode, PrivilegeMode nextMode, URV origPc);

    /// Create trap instruction information for mtinst/htinst.
    uint32_t createTrapInst(const DecodedInst* di, bool interrupt, unsigned cause,
                            URV info, uint64_t info2) const;

    /// Illegal instruction. Initiate an illegal instruction trap.
    /// This is used for one of the following:
    ///   - Invalid opcode.
    ///   - Extension instruction executed when extension is off in mstatus or misa.
    ///   - Machine mode instruction executed when not in machine mode.
    ///   - Invalid CSR.
    ///   - Write to a read-only CSR.
    void illegalInst(const DecodedInst*);

    /// Initiate a virtual instruction trap.
    void virtualInst(const DecodedInst*);

    /// Place holder for not-yet implemented instructions. Calls
    /// illegal instruction.
    void unimplemented(const DecodedInst*);

    /// Check address associated with an atomic memory operation (AMO) instruction. Return
    /// true if AMO access is allowed. Return false triggering an exception if address is
    /// misaligned.  If successful, the given virtual addr is replaced by the translated
    /// physical address. If the translation or the physical memory checks fail, faultAddr
    /// is set to the virtual address of the part of the access that faulted (the start of
    /// the second page when only the second page of a page-crossing access faults).
    ExceptionCause validateAmoAddr(uint64_t& addr, uint64_t& gaddr, uint64_t& faultAddr,
                                   unsigned accessSize);

    /// Perform the load part of an AMO instruction with a value tpye of LOAD_TYPE. Return
    /// true on success putting the sign extended loaded value in val. Return false if a
    /// trigger is tripped or an exception is encouterd in which case val is not modified
    /// and either an exception is taken or we enter debug mode. The accessed memory must
    /// have the given attribute (e.g. Pma::Arith, Pma::Swap ...) otherwise and access
    /// fault exception is taken. Load type is a singed integer type: int8_t, int16_t,
    /// int32_t, or int64_t.
    ///
    /// Example: for an amoadd.b instruction, the LOAD_TYPE would be int8_t and
    /// the URV type would be uint32_t on an RV32 machine. We read a byte of memory,
    /// sign extended to 32-bits and place those bits in val.
    ///
    /// The size of LOAD_TYPE must be less than or equal that of URV.
    template<typename LOAD_TYPE>
    bool amoLoad(const DecodedInst* di, uint64_t vaddr, Pma::Attrib attrib,
                 uint64_t& pa, uint64_t& gpa, uint64_t& val);

    /// Invalidate cache entries overlapping the bytes written by a
    /// store.
    void invalidateDecodeCache(URV addr, unsigned storeSize);

    /// Helper to shift/bit execute instruction with immediate
    /// operands: Signal an illegal instruction if immediate value is
    /// greater than XLEN-1 returning false; otherwise return true.
    bool checkShiftImmediate(const DecodedInst* di, URV imm);

    /// Helper to the run methods: Log (on the standard error) the
    /// cause of a stop signaled with an exception. Return true if
    /// program finished successfully, return false otherwise.  If
    /// traceFile is non-null, then trace the instruction that caused
    /// the stop.
    bool logStop(const CoreException& ce, uint64_t instCount, FILE* traceFile);

    /// Return true if mcycle is enabled (not inhibited by mcountinhibit /
    /// scountinhibit in sub-M modes).
    bool mcycleEnabled() const
    { return prevPerfControl_ & 1 & mcycleControl_; }

    /// Return true if minstret is enabled (not inhibited by mcountinhibit /
    /// scountinhibit in sub-M modes and not inhibited by the MINSTRECTCFG CSR).
    bool minstretEnabled() const
    { return prevPerfControl_ & 0x4 & minstretControl_; }

    /// Called when a CLINT address is written.
    /// Clear/set software-interrupt bit in the MIP CSR of
    /// corresponding hart if all the conditions are met. Set timer
    /// limit if timer-limit register is written. Update stVal: if location
    /// is outside the range of valid harts, set stVal to zero.  If it is
    /// in the software interrupt range then keep it least sig bit and zero
    /// the rest.
    void processClintWrite(uint64_t addr, unsigned size, URV& stVal);

    /// Called when a CLINT address is read.
    void processClintRead(uint64_t addr, unsigned size, uint64_t& val);

    /// Return true if a load or store of the given size may access the interrupt
    /// generator register at the given address. Other accesses take an access fault.
    bool intGenAccessOk(uint64_t addr, unsigned size) const;

    /// Return true if the given value may be stored to the interrupt generator register
    /// at the given address: reserved bits are zero and a guest number is in 1..GEILEN.
    bool intGenWriteOk(uint64_t addr, uint32_t value) const;

    /// Store the given value to the interrupt generator register at the given address.
    void intGenWrite(uint64_t addr, uint32_t value);

    /// Mask to extract shift amount from a integer register value to use
    /// in shift instructions. This returns 0x1f in 32-bit more and 0x3f
    /// in 64-bit mode.
    uint32_t shiftMask() const
    {
      if constexpr (std::is_same<URV, uint32_t>::value)
	return 0x1f;
      if constexpr (std::is_same<URV, uint64_t>::value)
	return 0x3f;
      assert(0 and "Register value type must be uint32_t or uint64_t.");
      return 0x1f;
    }

    /// Return true if maskable integer vector instruction is legal for
    /// current sew and lmul, current vstart, and mask-register
    /// destination register overlap. Check if vector extension is
    /// enabled. Take an illegal instruction exception and return false
    /// otherwise. This is for non-load, non-mask destination,
    /// non-reduction instructions.
    bool checkVecIntInst(const DecodedInst* di);

    /// Same as above but with explicit group multiplier and element width.
    bool checkVecIntInst(const DecodedInst* di, ElementWidth eew, GroupMultiplier gm);

    /// Return true if given effective element widht and group multiplier are valid for
    /// given vector load/store instruction and if destination/source overlap is valid and
    /// if vstart value is valid. Return false otherwise. Do not take an exception on
    /// invalid configs.
    bool isLegalVecLdSt(const DecodedInst* di, ElementWidth eew, GroupMultiplier gm);

    /// Return true if given arithmetic (non load/store) instruction is
    /// legal. Check if vector extension is enabled. Check if the
    /// current sew/lmul is legal. Return true if legal. Take an
    /// illegal instruction exception and return false otherwise. This
    /// is for integer instructions.
    bool checkSewLmulVstart(const DecodedInst* di);

    /// Similar to above but includes check for floating point operations (is F/D/ZFH
    /// enabled ...).
    bool checkFpSewLmulVstart(const DecodedInst* di, bool wide = false,
			      bool (Hart::*fp16LegalFn)() const = &Hart::isZvfhLegal);

    /// Return true if maskable floating point vector instruction is
    /// legal. Take an illegal instruction exception and return false
    /// otherwise.
    bool checkVecFpInst(const DecodedInst* di, bool wide = false,
			bool (Hart::*fp16LegalFn)() const = &Hart::isZvfhLegal);

    /// Return true if each vector operand in the given list is a multiple of the
    /// effective group multiplier (max(1, gourpX8/8)). Initiate an illegal instruction
    /// trap and return false otherwise. Record the effective group multiplier of each
    /// operand for logging. The opList specifies the vector operands in order.
    bool checkVecOpsVsEmul(const DecodedInst* di, unsigned groupX8,
                           std::initializer_list<unsigned> opList);

    /// Similar to the above but supporing wide operands where the wide register number
    /// must be a multiple of the effective group multiplier (max(1, 2*gourpX8/8)). Also
    /// check for destination-source overlap and source-source overlap.
    ///
    /// The opList consist of vector-operand/flag pairs where the flag is true if
    /// the operand is widened.
    ///
    /// In some vector operations the first opeand (vd) is also a source, for those
    /// destAlsoSrc should be set to true.
    bool checkVecOpsVsEmul(const DecodedInst* di, unsigned groupX8,
                           std::initializer_list<std::pair<unsigned,bool>> opList,
                           bool destAlsoSrc = false);

    /// Return if mask producing instruction (e.g. vmseq) is
    /// legal. Check if vector operands are multiples of the given
    /// group multiplier (scaled by 8). Return true if legal.  Return
    /// false initiating an illegal instruction trap otherwise.
    bool checkVecMaskInst(const DecodedInst* di, unsigned op0, unsigned op1,
			  unsigned groupX8);

    /// Similar to the above but for 3 vector operand instructions.
    bool checkVecMaskInst(const DecodedInst* di, unsigned op0, unsigned op1,
			  unsigned op2, unsigned groupX8);


    /// Similar to the above but for floating point instructions.
    bool checkVecFpMaskInst(const DecodedInst* di, unsigned op0, unsigned op1,
				 unsigned groupX8);

    /// Similar to the above but for floating point instructions with 3
    /// vector operands.
    bool checkVecFpMaskInst(const DecodedInst* di, unsigned op0, unsigned op1,
				 unsigned op2, unsigned groupX8);

    /// Similar to the above but for vector load/store indexed.
    /// Checks overlap for vd/vs3 and index registers.
    bool checkVecLdStIndexedInst(const DecodedInst* di, unsigned vd, unsigned vi,
                                  unsigned offsetWidth, unsigned offsetGroupX8,
                                  unsigned fieldCount);

    /// Check reduction vector operands against the group multiplier. Record operands
    /// group multiplier for tracing.
    bool checkRedOpVsEmul(const DecodedInst* di);

    /// Check wideining reduction vector operands against the group multiplier. Record
    /// operands group multiplier for tracing.
    bool checkWideRedOpVsEmul(const DecodedInst* di);

    /// Check destination and index operands against the group multipliers. Return
    /// true if operand is a multiple of multiplier and false otherwise. Record
    /// group multipliers for tracing
    bool checkIndexedOpsVsEmul(const DecodedInst* di, unsigned op0, unsigned op1,
                               unsigned groupX8, unsigned offsetGroupX8);

    /// Performs an in-place group-wise reduction on a series of vector registers.
    /// Does nothing if LMUL <= 1.
    template <typename ELEM_TYPE>
    void doVecFpRedSumGroup(std::vector<ELEM_TYPE>& elems, ElementWidth eew, unsigned groupX8);

    /// Performs an in-place tree sum reduction on adjacent vector elements (starting
    /// at index 0) until numResult is remaining.
    template <typename ELEM_TYPE>
    void doVecFpRedSumAdjacent(std::vector<ELEM_TYPE>& elems, unsigned numElems,
                              unsigned numResult);

    /// Performs an in-place tree sum reduction on every other vector element (starting
    /// at index 0) until numResult is remaining.
    template <typename ELEM_TYPE>
    void doVecFpRedSumStride(std::vector<ELEM_TYPE>& elems, unsigned numElems,
                              unsigned numResult);

    /// Sum the first numElems elements (one register row) with 64-bit chunk
    /// folding and leave the sum in elems[0]: in every 256-bit chunk the four
    /// 64-bit pieces are added element by element, (p0 + p1) + (p2 + p3), the
    /// elements of the resulting 64-bit piece are folded as a balanced tree of
    /// adjacent elements, and the chunk sums are added as a balanced tree of
    /// adjacent chunks.
    template <typename ELEM_TYPE>
    void doVecFpRedSum256bChunk64bFold(std::vector<ELEM_TYPE>& elems, unsigned numElems);

    /// Emit a trace record for the given branch instruction or trap in the
    /// branch trace file.
    void traceBranch(const DecodedInst* di);

    /// Emit a cache trace record.
    void traceCache(uint64_t virtAddr, uint64_t pa1, uint64_t pa2, bool r, bool w,
                    bool x, bool fencei, bool inval);

    /// Called at the end of successful vector instruction to clear the
    /// vstart register and mark VS dirty if a vector register was
    /// updated or if configured to always mark dirty.
    void postVecSuccess(const DecodedInst* di);

    /// Called at the end of a trapping vector instruction to mark VS
    /// dirty if a vector register was updated.
    void postVecFail(const DecodedInst* di);

    /// The program counter is adjusted (size of current instruction
    /// added) before any of the following exec methods are called. To
    /// get the address before adjustment, use currPc_.

    void execBeq(const DecodedInst*);
    void execBne(const DecodedInst*);
    void execBeqi(const DecodedInst*);
    void execBnei(const DecodedInst*);
    void execBlt(const DecodedInst*);
    void execBltu(const DecodedInst*);
    void execBge(const DecodedInst*);
    void execBgeu(const DecodedInst*);
    void execJalr(const DecodedInst*);
    void execJal(const DecodedInst*);
    void execLui(const DecodedInst*);
    void execAuipc(const DecodedInst*);
    void execAddi(const DecodedInst*);
    void execSlli(const DecodedInst*);
    void execSlti(const DecodedInst*);
    void execSltiu(const DecodedInst*);
    void execXori(const DecodedInst*);
    void execSrli(const DecodedInst*);
    void execSrai(const DecodedInst*);
    void execOri(const DecodedInst*);
    void execAndi(const DecodedInst*);
    void execAdd(const DecodedInst*);
    void execSub(const DecodedInst*);
    void execSll(const DecodedInst*);
    void execSlt(const DecodedInst*);
    void execSltu(const DecodedInst*);
    void execXor(const DecodedInst*);
    void execSrl(const DecodedInst*);
    void execSra(const DecodedInst*);
    void execOr(const DecodedInst*);
    void execAnd(const DecodedInst*);

    void execFence(const DecodedInst*);
    void execFence_tso(const DecodedInst*);
    void execFencei(const DecodedInst*);

    void execEcall(const DecodedInst*);
    void execEbreak(const DecodedInst*);
    void execMret(const DecodedInst*);
    void execSret(const DecodedInst*);
    void execMnret(const DecodedInst*);
    void execWfi(const DecodedInst*);

    void execDret(const DecodedInst*);

    void execSfence_vma(const DecodedInst*);

    void execCsrrw(const DecodedInst*);
    void execCsrrs(const DecodedInst*);
    void execCsrrc(const DecodedInst*);
    void execCsrrwi(const DecodedInst*);
    void execCsrrsi(const DecodedInst*);
    void execCsrrci(const DecodedInst*);

    void execLb(const DecodedInst*);
    void execLh(const DecodedInst*);
    void execLw(const DecodedInst*);
    void execLbu(const DecodedInst*);
    void execLhu(const DecodedInst*);

    void execSb(const DecodedInst*);
    void execSh(const DecodedInst*);
    void execSw(const DecodedInst*);

    void execMul(const DecodedInst*);
    void execMulh(const DecodedInst*);
    void execMulhsu(const DecodedInst*);
    void execMulhu(const DecodedInst*);
    void execDiv(const DecodedInst*);
    void execDivu(const DecodedInst*);
    void execRem(const DecodedInst*);
    void execRemu(const DecodedInst*);

    // rv64i
    void execLwu(const DecodedInst*);
    void execLd(const DecodedInst*);
    void execSd(const DecodedInst*);
    void execSlliw(const DecodedInst*);
    void execSrliw(const DecodedInst*);
    void execSraiw(const DecodedInst*);
    void execAddiw(const DecodedInst*);
    void execAddw(const DecodedInst*);
    void execSubw(const DecodedInst*);
    void execSllw(const DecodedInst*);
    void execSrlw(const DecodedInst*);
    void execSraw(const DecodedInst*);

    // rv128i
    void execLq(const DecodedInst*);
    void execSq(const DecodedInst*);

    // rv64m
    void execMulw(const DecodedInst*);
    void execDivw(const DecodedInst*);
    void execDivuw(const DecodedInst*);
    void execRemw(const DecodedInst*);
    void execRemuw(const DecodedInst*);

    // rv32f
    void execFlw(const DecodedInst*);
    void execFsw(const DecodedInst*);
    void execFmadd_s(const DecodedInst*);
    void execFmsub_s(const DecodedInst*);
    void execFnmsub_s(const DecodedInst*);
    void execFnmadd_s(const DecodedInst*);
    void execFadd_s(const DecodedInst*);
    void execFsub_s(const DecodedInst*);
    void execFmul_s(const DecodedInst*);
    void execFdiv_s(const DecodedInst*);
    void execFsqrt_s(const DecodedInst*);
    void execFsgnj_s(const DecodedInst*);
    void execFsgnjn_s(const DecodedInst*);
    void execFsgnjx_s(const DecodedInst*);
    void execFmin_s(const DecodedInst*);
    void execFmax_s(const DecodedInst*);
    void execFcvt_w_s(const DecodedInst*);
    void execFcvt_wu_s(const DecodedInst*);
    void execFmv_x_w(const DecodedInst*);
    void execFeq_s(const DecodedInst*);
    void execFlt_s(const DecodedInst*);
    void execFle_s(const DecodedInst*);
    void execFclass_s(const DecodedInst*);
    void execFcvt_s_w(const DecodedInst*);
    void execFcvt_s_wu(const DecodedInst*);
    void execFmv_w_x(const DecodedInst*);

    // rv32f + rv64
    void execFcvt_l_s(const DecodedInst*);
    void execFcvt_lu_s(const DecodedInst*);
    void execFcvt_s_l(const DecodedInst*);
    void execFcvt_s_lu(const DecodedInst*);

    // rv32d
    void execFld(const DecodedInst*);
    void execFsd(const DecodedInst*);
    void execFmadd_d(const DecodedInst*);
    void execFmsub_d(const DecodedInst*);
    void execFnmsub_d(const DecodedInst*);
    void execFnmadd_d(const DecodedInst*);
    void execFadd_d(const DecodedInst*);
    void execFsub_d(const DecodedInst*);
    void execFmul_d(const DecodedInst*);
    void execFdiv_d(const DecodedInst*);
    void execFsgnj_d(const DecodedInst*);
    void execFsgnjn_d(const DecodedInst*);
    void execFsgnjx_d(const DecodedInst*);
    void execFmin_d(const DecodedInst*);
    void execFmax_d(const DecodedInst*);
    void execFcvt_d_s(const DecodedInst*);
    void execFcvt_s_d(const DecodedInst*);
    void execFsqrt_d(const DecodedInst*);
    void execFle_d(const DecodedInst*);
    void execFlt_d(const DecodedInst*);
    void execFeq_d(const DecodedInst*);
    void execFcvt_w_d(const DecodedInst*);
    void execFcvt_wu_d(const DecodedInst*);
    void execFcvt_d_w(const DecodedInst*);
    void execFcvt_d_wu(const DecodedInst*);
    void execFclass_d(const DecodedInst*);

    // rv32d + rv64
    void execFcvt_l_d(const DecodedInst*);
    void execFcvt_lu_d(const DecodedInst*);
    void execFcvt_d_l(const DecodedInst*);
    void execFcvt_d_lu(const DecodedInst*);
    void execFmv_d_x(const DecodedInst*);
    void execFmv_x_d(const DecodedInst*);

    // zfh (half precision floating point)
    void execFlh(const DecodedInst*);
    void execFsh(const DecodedInst*);
    void execFmadd_h(const DecodedInst*);
    void execFmsub_h(const DecodedInst*);
    void execFnmsub_h(const DecodedInst*);
    void execFnmadd_h(const DecodedInst*);
    void execFadd_h(const DecodedInst*);
    void execFsub_h(const DecodedInst*);
    void execFmul_h(const DecodedInst*);
    void execFdiv_h(const DecodedInst*);
    void execFsqrt_h(const DecodedInst*);
    void execFsgnj_h(const DecodedInst*);
    void execFsgnjn_h(const DecodedInst*);
    void execFsgnjx_h(const DecodedInst*);
    void execFmin_h(const DecodedInst*);
    void execFmax_h(const DecodedInst*);
    void execFcvt_s_h(const DecodedInst*);
    void execFcvt_d_h(const DecodedInst*);
    void execFcvt_h_s(const DecodedInst*);
    void execFcvt_h_d(const DecodedInst*);
    void execFcvt_w_h(const DecodedInst*);
    void execFcvt_wu_h(const DecodedInst*);
    void execFmv_x_h(const DecodedInst*);
    void execFeq_h(const DecodedInst*);
    void execFlt_h(const DecodedInst*);
    void execFle_h(const DecodedInst*);
    void execFclass_h(const DecodedInst*);
    void execFcvt_h_w(const DecodedInst*);
    void execFcvt_h_wu(const DecodedInst*);
    void execFmv_h_x(const DecodedInst*);

    // zfh + rv64
    void execFcvt_l_h(const DecodedInst*);
    void execFcvt_lu_h(const DecodedInst*);
    void execFcvt_h_l(const DecodedInst*);
    void execFcvt_h_lu(const DecodedInst*);

    // atomic
    template <typename OP>
    void execAmo32Op(const DecodedInst*, Pma::Attrib attrib, OP op);
    void execAmoadd_w(const DecodedInst*);
    void execAmoswap_w(const DecodedInst*);
    void execLr_w(const DecodedInst*);
    void execSc_w(const DecodedInst*);
    void execAmoxor_w(const DecodedInst*);
    void execAmoor_w(const DecodedInst*);
    void execAmoand_w(const DecodedInst*);
    void execAmomin_w(const DecodedInst*);
    void execAmomax_w(const DecodedInst*);
    void execAmominu_w(const DecodedInst*);
    void execAmomaxu_w(const DecodedInst*);

    // Zabha: byte and halfword atomics
    template <typename OP>
    void execAmo8Op(const DecodedInst*, Pma::Attrib attrib, OP op);
    template <typename OP>
    void execAmo16Op(const DecodedInst*, Pma::Attrib attrib, OP op);
    void execAmoswap_b(const DecodedInst*);
    void execAmoadd_b(const DecodedInst*);
    void execAmoxor_b(const DecodedInst*);
    void execAmoand_b(const DecodedInst*);
    void execAmoor_b(const DecodedInst*);
    void execAmomin_b(const DecodedInst*);
    void execAmomax_b(const DecodedInst*);
    void execAmominu_b(const DecodedInst*);
    void execAmomaxu_b(const DecodedInst*);
    void execAmoswap_h(const DecodedInst*);
    void execAmoadd_h(const DecodedInst*);
    void execAmoxor_h(const DecodedInst*);
    void execAmoand_h(const DecodedInst*);
    void execAmoor_h(const DecodedInst*);
    void execAmomin_h(const DecodedInst*);
    void execAmomax_h(const DecodedInst*);
    void execAmominu_h(const DecodedInst*);
    void execAmomaxu_h(const DecodedInst*);
    void execAmocas_b(const DecodedInst*);
    void execAmocas_h(const DecodedInst*);

    // atomic + rv64
    template <typename OP>
    void execAmo64Op(const DecodedInst*, Pma::Attrib attrib, OP op);
    void execAmoadd_d(const DecodedInst*);
    void execAmoswap_d(const DecodedInst*);
    void execLr_d(const DecodedInst*);
    void execSc_d(const DecodedInst*);
    void execAmoxor_d(const DecodedInst*);
    void execAmoor_d(const DecodedInst*);
    void execAmoand_d(const DecodedInst*);
    void execAmomin_d(const DecodedInst*);
    void execAmomax_d(const DecodedInst*);
    void execAmominu_d(const DecodedInst*);
    void execAmomaxu_d(const DecodedInst*);

    // Bit manipulation: zbb
    void execClz(const DecodedInst*);
    void execCtz(const DecodedInst*);
    void execCpop(const DecodedInst*);
    void execClzw(const DecodedInst*);
    void execCtzw(const DecodedInst*);
    void execCpopw(const DecodedInst*);
    void execMin(const DecodedInst*);
    void execMax(const DecodedInst*);
    void execMinu(const DecodedInst*);
    void execMaxu(const DecodedInst*);
    void execSext_b(const DecodedInst*);
    void execSext_h(const DecodedInst*);
    void execAndn(const DecodedInst*);
    void execOrc_b(const DecodedInst*);
    void execOrn(const DecodedInst*);
    void execXnor(const DecodedInst*);
    void execRol(const DecodedInst*);
    void execRor(const DecodedInst*);
    void execRori(const DecodedInst*);
    void execRolw(const DecodedInst*);
    void execRorw(const DecodedInst*);
    void execRoriw(const DecodedInst*);
    void execPack(const DecodedInst*);
    void execSlli_uw(const DecodedInst*);
    void execPackh(const DecodedInst*);   // Zbkb
    void execPackw(const DecodedInst*);   // rename zext_h, in Zbb
    void execBrev8(const DecodedInst*);   // In Zbkb
    void execRev8_32(const DecodedInst*);
    void execRev8_64(const DecodedInst*);
    void execUnzip(const DecodedInst*);
    void execZip(const DecodedInst*);

    void execXperm_n(const DecodedInst*); // Zbkx
    void execXperm_b(const DecodedInst*); // Zbkx

    // Bit manipulation: zbs
    void execBset(const DecodedInst*);
    void execBclr(const DecodedInst*);
    void execBinv(const DecodedInst*);
    void execBext(const DecodedInst*);
    void execBseti(const DecodedInst*);
    void execBclri(const DecodedInst*);
    void execBinvi(const DecodedInst*);
    void execBexti(const DecodedInst*);

    void execClmul(const DecodedInst*);
    void execClmulh(const DecodedInst*);
    void execClmulr(const DecodedInst*);

    void execSh1add(const DecodedInst*);
    void execSh2add(const DecodedInst*);
    void execSh3add(const DecodedInst*);
    void execSh1add_uw(const DecodedInst*);
    void execSh2add_uw(const DecodedInst*);
    void execSh3add_uw(const DecodedInst*);
    void execAdd_uw(const DecodedInst*);

    /// Vector instruction support.

    /// Return true if destination/source vector operand overlap is allowed.
    static bool checkDestSourceOverlap(unsigned dest, unsigned destWidth,
                                       unsigned destGroupX8, unsigned src,
                                       unsigned srcWidth, unsigned srcGroupX8);

    /// Return true if source/source overlap is allowed. No overlap is allowed if element
    /// widths are different. Source vector numbers are s1 and s2.
    static bool checkSourceOverlap(unsigned s1, unsigned eew1, unsigned group1X8,
                                   unsigned s2, unsigned eew2, unsigned group2X8);

    /// Return true if destination and source groups do overlap.
    static constexpr bool hasDestSourceOverlap(unsigned dest, unsigned destGroupX8,
                                               unsigned src, unsigned srcGroupX8)
    {
      unsigned srcGroup = srcGroupX8 >= 8 ? srcGroupX8/8 : 1;
      unsigned destGroup = destGroupX8 >= 8 ? destGroupX8/8 : 1;
      return (src < dest + destGroup and dest < src + srcGroup);
    }

    /// Code common to execVsetvli, and execVsetvl. Return true on success and false if an
    /// illegal instruction trap must be taken.
    bool vsetvl(unsigned rd, unsigned rs1, URV vtypeVal);

    /// Return true if the given VTYPE value is legal according to vsetvl semantics:
    /// VILL bit clear, no reserved bits set, ALTFMT only if supported and SEW < 32,
    /// and SEW/LMUL supported by the implementation.
    bool isLegalVtype(URV vtypeVal) const;

    /// Return true if VTYPE.ALTFMT is supported by any of the enabled extensions.
    bool isAltfmtSupported() const;

    void execVsetvli(const DecodedInst*);
    void execVsetivli(const DecodedInst*);
    void execVsetvl(const DecodedInst*);

    /// Helper to vector vv instructions (eg vadd.vv, vsub.vv). Operation
    /// to be performed (eg. add, sub) is passed in op.
    template<typename ELEM_TYPE>
    void vop_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		unsigned start, unsigned elems, bool masked,
		std::function<ELEM_TYPE(ELEM_TYPE, ELEM_TYPE)> op);

    /// Same as vop_vv, but for floating-point operations. This updates
    /// incremental fp flags for each vector element.
    template<typename ELEM_TYPE>
    void vfop_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		 unsigned start, unsigned elems, bool masked,
		 std::function<ELEM_TYPE(ELEM_TYPE, ELEM_TYPE)> fop);

    /// Helper to vector vv instructions (eg vadd.vx, vsub.vx). Operation
    /// to be performed (eg. add, sub) is passed in op.
    template<typename ELEM_TYPE>
    void vop_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
		unsigned start, unsigned elems, bool masked,
		std::function<ELEM_TYPE(ELEM_TYPE, ELEM_TYPE)> op);

    /// Helper to vector mask vv instructions (eg vmseq.vv). Operation
    /// to be performed (eg. equal_to) passed in op.
    template<typename ELEM_TYPE>
    void vmop_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		 unsigned start, unsigned elems, bool masked,
		 std::function<bool(ELEM_TYPE, ELEM_TYPE)> op);

    /// Helper to vector mask vv instructions (eg vmseq.vx). Operation
    /// to be performed (eg. equal_to) passed in op.
    template<typename ELEM_TYPE>
    void vmop_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
		 unsigned start, unsigned elems, bool masked,
		 std::function<bool(ELEM_TYPE, ELEM_TYPE)> op);

    /// Helper to vector vv integer instructions. Operation to be
    /// performed (e.g. std::plus for vadd.vv) is passed in op.
    template<typename OP>
    void execVop_vv(const DecodedInst*, OP op);

    /// Helper to vector vv instructions and unsigned integer element
    /// types. Operation to be performed (e.g. std::plus for vadd.vv)
    /// is passed in op.
    template<typename OP>
    void execVopu_vv(const DecodedInst*, OP op);

    /// Helper to vector vx integer instructions. Operation to be
    /// performed (e.g. std::plus for vadd.vv) is passed in op.
    template<typename OP>
    void execVop_vx(const DecodedInst*, OP op);

    /// Helper to vector vx instructions and unsigned integer element
    /// types. Operation to be performed (e.g. std::plus for vadd.vv)
    /// is passed in op.
    template<typename OP>
    void execVopu_vx(const DecodedInst*, OP op);

    /// Helper to vector vi integer instructions. Operation to be
    /// performed (e.g. std::plus for vadd.vv) is passed in op.
    template<typename OP>
    void execVop_vi(const DecodedInst*, OP op);

    /// Helper to vector vi instructions and unsigned integer element
    /// types. Operation to be performed (e.g. std::plus for vadd.vv)
    /// is passed in op.
    template<typename OP>
    void execVopu_vi(const DecodedInst*, OP op);

    /// Helper to vector vs integer reduction instructions (eg
    /// vredsum.vs). Operation to be performed (eg. std::plus) is
    /// passed in op.
    template<typename ELEM_TYPE>
    void vredop_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked,
		   std::function<ELEM_TYPE(ELEM_TYPE, ELEM_TYPE)> op);

    /// Helper to vector vs integer reduction instructions (eg vredsum.vs). Operation
    /// to be performed (eg. std::plus) is passed in op.
    template<typename OP>
    void execVredop_vs(const DecodedInst*, OP op);

    /// Helper to vector vs unsigned integer reduction instructions
    /// (eg vredmaxu.vs). Operation to be performed (eg. std::max) is
    /// passed in op.
    template<typename OP>
    void execVredopu_vs(const DecodedInst*, OP op);

    /// Helper to vector mm mask bitwise instructions
    /// (eg vmand.mm). Operation to be performed (eg. std::max) is
    /// passed in op.
    template <typename OP>
    void execVmop_mm(const DecodedInst* di, OP op);

    void execVadd_vv(const DecodedInst*);
    void execVadd_vx(const DecodedInst*);
    void execVadd_vi(const DecodedInst*);

    void execVsub_vv(const DecodedInst*);
    void execVsub_vx(const DecodedInst*);

    void execVrsub_vx(const DecodedInst*);
    void execVrsub_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwadd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwaddu_vv(const DecodedInst*);
    void execVwadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwadd_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwaddu_vx(const DecodedInst*);
    void execVwadd_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwsub_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwsubu_vx(const DecodedInst*);
    void execVwsub_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwsub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwsubu_vv(const DecodedInst*);
    void execVwsub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwadd_wv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwaddu_wv(const DecodedInst*);
    void execVwadd_wv(const DecodedInst*);

    void execVwaddu_wx(const DecodedInst*);
    void execVwadd_wx(const DecodedInst*);
    void execVwsubu_wx(const DecodedInst*);
    void execVwsub_wx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwsub_wv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwsubu_wv(const DecodedInst*);
    void execVwsub_wv(const DecodedInst*);

    void execVmseq_vv(const DecodedInst*);
    void execVmseq_vx(const DecodedInst*);
    void execVmseq_vi(const DecodedInst*);

    void execVmsne_vv(const DecodedInst*);
    void execVmsne_vx(const DecodedInst*);
    void execVmsne_vi(const DecodedInst*);

    void execVmsltu_vv(const DecodedInst*);
    void execVmslt_vv(const DecodedInst*);

    void execVmsltu_vx(const DecodedInst*);
    void execVmslt_vx(const DecodedInst*);

    void execVmsleu_vv(const DecodedInst*);
    void execVmsleu_vx(const DecodedInst*);
    void execVmsleu_vi(const DecodedInst*);

    void execVmsle_vv(const DecodedInst*);
    void execVmsle_vx(const DecodedInst*);
    void execVmsle_vi(const DecodedInst*);

    void execVmsgtu_vx(const DecodedInst*);
    void execVmsgtu_vi(const DecodedInst*);
    void execVmsgt_vx(const DecodedInst*);
    void execVmsgt_vi(const DecodedInst*);

    void execVminu_vv(const DecodedInst*);
    void execVminu_vx(const DecodedInst*);
    void execVmin_vv(const DecodedInst*);
    void execVmin_vx(const DecodedInst*);


    void execVmaxu_vv(const DecodedInst*);
    void execVmaxu_vx(const DecodedInst*);
    void execVmax_vv(const DecodedInst*);
    void execVmax_vx(const DecodedInst*);

    void execVand_vv(const DecodedInst*);
    void execVand_vx(const DecodedInst*);
    void execVand_vi(const DecodedInst*);

    void execVor_vv(const DecodedInst*);
    void execVor_vx(const DecodedInst*);
    void execVor_vi(const DecodedInst*);

    void execVxor_vv(const DecodedInst*);
    void execVxor_vx(const DecodedInst*);
    void execVxor_vi(const DecodedInst*);

    void execVsll_vv(const DecodedInst*);
    void execVsll_vx(const DecodedInst*);
    void execVsll_vi(const DecodedInst*);

    void execVsrl_vv(const DecodedInst*);
    void execVsrl_vx(const DecodedInst*);
    void execVsrl_vi(const DecodedInst*);

    void execVsra_vv(const DecodedInst*);
    void execVsra_vx(const DecodedInst*);
    void execVsra_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnsr_wv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		unsigned start, unsigned elems, bool masked);
    void execVnsrl_wv(const DecodedInst*);
    void execVnsra_wv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnsr_wx(unsigned vd, unsigned vs1, URV e2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVnsrl_wx(const DecodedInst*);
    void execVnsrl_wi(const DecodedInst*);
    void execVnsra_wx(const DecodedInst*);
    void execVnsra_wi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrgather_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                     unsigned start, unsigned elems, bool masked);
    void execVrgather_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrgather_vx(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                     unsigned start, unsigned elems, bool masked);
    void execVrgather_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrgather_vi(unsigned vd, unsigned vs1, uint32_t imm, unsigned group,
                     unsigned start, unsigned elems, bool masked);
    void execVrgather_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrgatherei16_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                         unsigned start, unsigned elems, bool masked);
    void execVrgatherei16_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vcompress_vm(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                      unsigned start, unsigned elems);
    void execVcompress_vm(const DecodedInst*);

    void execVredsum_vs(const DecodedInst*);
    void execVredand_vs(const DecodedInst*);
    void execVredor_vs(const DecodedInst*);
    void execVredxor_vs(const DecodedInst*);
    void execVredminu_vs(const DecodedInst*);
    void execVredmin_vs(const DecodedInst*);
    void execVredmaxu_vs(const DecodedInst*);
    void execVredmax_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwredsum_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		     unsigned start, unsigned elems, bool masked);
    void execVwredsumu_vs(const DecodedInst*);
    void execVwredsum_vs(const DecodedInst*);

    void execVmand_mm(const DecodedInst*);
    void execVmnand_mm(const DecodedInst*);
    void execVmandn_mm(const DecodedInst*);
    void execVmxor_mm(const DecodedInst*);
    void execVmor_mm(const DecodedInst*);
    void execVmnor_mm(const DecodedInst*);
    void execVmorn_mm(const DecodedInst*);
    void execVmxnor_mm(const DecodedInst*);
    void execVcpop_m(const DecodedInst*);
    void execVfirst_m(const DecodedInst*);
    void execVmsbf_m(const DecodedInst*);
    void execVmsif_m(const DecodedInst*);
    void execVmsof_m(const DecodedInst*);
    void execViota_m(const DecodedInst*);
    void execVid_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vslideup(unsigned vd, unsigned vs1, URV amount, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVslideup_vx(const DecodedInst*);
    void execVslideup_vi(const DecodedInst*);
    void execVslide1up_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vslidedown(unsigned vd, unsigned vs1, URV amount, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVslidedown_vx(const DecodedInst*);
    void execVslidedown_vi(const DecodedInst*);
    void execVslide1down_vx(const DecodedInst*);

    void execVfslide1up_vf(const DecodedInst*);
    void execVfslide1down_vf(const DecodedInst*);

    void execVmul_vv(const DecodedInst*);
    void execVmul_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmulh_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmulh_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmulh_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmulh_vx(const DecodedInst*);

    void execVmulhu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmulhu_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVmulhu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmulhsu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVmulhsu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmulhsu_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVmulhsu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmadd_vv(unsigned vd, unsigned rs1, unsigned v2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVmadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmadd_vx(unsigned vd, unsigned rs1, unsigned v2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVmadd_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnmsub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVnmsub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnmsub_vx(unsigned vd, unsigned rs1, unsigned v2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVnmsub_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmacc_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVmacc_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmacc_vx(unsigned vd, unsigned rs1, unsigned v2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVmacc_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnmsac_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVnmsac_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnmsac_vx(unsigned vd, unsigned rs1, unsigned v2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVnmsac_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmulu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmulu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmulu_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmulu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmul_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmul_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmul_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmul_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmulsu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmulsu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmulsu_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmulsu_vx(const DecodedInst*);

    // This is used for vwmacc.vv and vwmaccu.vv.
    template<typename ELEM_TYPE>
    void vwmacc_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);

    void execVwmaccu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmaccu_vx(unsigned vd, ELEM_TYPE e1, unsigned vs2, unsigned group,
                    unsigned start, unsigned elems, bool masked);
    void execVwmaccu_vx(const DecodedInst*);

    void execVwmacc_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmacc_vx(unsigned vd, ELEM_TYPE e1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwmacc_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmaccsu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                     unsigned start, unsigned elems, bool masked);
    void execVwmaccsu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmaccsu_vx(unsigned vd, ELEM_TYPE e1, unsigned vs2, unsigned group,
                     unsigned start, unsigned elems, bool masked);
    void execVwmaccsu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwmaccus_vx(unsigned vd, ELEM_TYPE e1, unsigned vs2, unsigned group,
                     unsigned start, unsigned elems, bool masked);
    void execVwmaccus_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vdivu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVdivu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vdivu_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVdivu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vdiv_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVdiv_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vdiv_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVdiv_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vremu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVremu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vremu_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVremu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrem_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVrem_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrem_vx(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVrem_vx(const DecodedInst*);

    template<typename ELEM_TYPE, typename FROM_TYPE>
    void vsext(unsigned vd, unsigned vs1, unsigned group, unsigned fromGroup,
               unsigned start, unsigned elems, bool masked);
    void execVsext_vf2(const DecodedInst*);
    void execVsext_vf4(const DecodedInst*);
    void execVsext_vf8(const DecodedInst*);

    template<typename ELEM_TYPE, typename FROM_TYPE>
    void vzext(unsigned vd, unsigned vs1, unsigned group, unsigned from,
               unsigned start, unsigned elems, bool masked);
    void execVzext_vf2(const DecodedInst*);
    void execVzext_vf4(const DecodedInst*);
    void execVzext_vf8(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vadc_vvm(unsigned vd, unsigned vs1, unsigned vs2, unsigned vcin,
                  unsigned group, unsigned start, unsigned elems);

    template<typename ELEM_TYPE>
    void vadc_vxm(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned vcin,
                  unsigned group, unsigned start, unsigned elems);

    template<typename ELEM_TYPE>
    void vsbc_vvm(unsigned vd, unsigned vs1, unsigned vs2, unsigned vbin,
                  unsigned group, unsigned start, unsigned elems);

    template<typename ELEM_TYPE>
    void vsbc_vxm(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned vbin,
                  unsigned group, unsigned start, unsigned elems);

    template<typename ELEM_TYPE>
    void vmadc_vvm(unsigned vcout, unsigned vs1, unsigned vs2, bool carry,
                   unsigned vcin, unsigned group, unsigned start,
                   unsigned elems);

    template<typename ELEM_TYPE>
    void vmadc_vxm(unsigned vcout, unsigned vs1, ELEM_TYPE e2, bool carry,
                   unsigned vcin, unsigned group, unsigned start,
                   unsigned elems);

    template<typename ELEM_TYPE>
    void vmsbc_vvm(unsigned vbout, unsigned vs1, unsigned vs2, bool borrow,
                   unsigned vbin, unsigned group, unsigned start,
                   unsigned elems);

    template<typename ELEM_TYPE>
    void vmsbc_vxm(unsigned vbout, unsigned vs1, ELEM_TYPE e2, bool borrow,
                   unsigned vbin, unsigned group, unsigned start,
                   unsigned elems);

    void execVadc_vvm(const DecodedInst*);
    void execVadc_vxm(const DecodedInst*);
    void execVadc_vim(const DecodedInst*);
    void execVsbc_vvm(const DecodedInst*);
    void execVsbc_vxm(const DecodedInst*);
    void execVmadc_vvm(const DecodedInst*);
    void execVmadc_vxm(const DecodedInst*);
    void execVmadc_vim(const DecodedInst*);
    void execVmsbc_vvm(const DecodedInst*);
    void execVmsbc_vxm(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmerge_vvm(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems);
    void execVmerge_vvm(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmerge_vxm(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems);
    void execVmerge_vxm(const DecodedInst*);

    void execVmerge_vim(const DecodedInst*);

    void execVmv_x_s(const DecodedInst*);
    void execVmv_s_x(const DecodedInst*);
    void execVfmv_f_s(const DecodedInst*);
    void execVfmv_s_f(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmv_v_v(unsigned vd, unsigned vs1, unsigned group,
                 unsigned start, unsigned elems);
    void execVmv_v_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmv_v_x(unsigned vd, ELEM_TYPE e1, unsigned group,
                 unsigned start, unsigned elems);
    void execVmv_v_x(const DecodedInst*);
    void execVmv_v_i(const DecodedInst*);

    void vmvr_v(const DecodedInst*, unsigned nr);
    void execVmv1r_v(const DecodedInst*);
    void execVmv2r_v(const DecodedInst*);
    void execVmv4r_v(const DecodedInst*);
    void execVmv8r_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vsaddu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVsaddu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vsaddu_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVsaddu_vx(const DecodedInst*);
    void execVsaddu_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vsadd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVsadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vsadd_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVsadd_vx(const DecodedInst*);
    void execVsadd_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vssubu_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVssubu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vssubu_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVssubu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vssub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVssub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vssub_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVssub_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vaadd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVaadd_vv(const DecodedInst*);
    void execVaaddu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vaadd_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVaadd_vx(const DecodedInst*);
    void execVaaddu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vasub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVasub_vv(const DecodedInst*);
    void execVasubu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vasub_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVasub_vx(const DecodedInst*);
    void execVasubu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vsmul_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVsmul_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vsmul_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVsmul_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vssr_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVssrl_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vssr_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVssrl_vx(const DecodedInst*);
    void execVssrl_vi(const DecodedInst*);

    void execVssra_vv(const DecodedInst*);
    void execVssra_vx(const DecodedInst*);
    void execVssra_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnclip_wv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVnclipu_wv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vnclip_wx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVnclipu_wx(const DecodedInst*);
    void execVnclipu_wi(const DecodedInst*);

    void execVnclip_wv(const DecodedInst*);
    void execVnclip_wx(const DecodedInst*);
    void execVnclip_wi(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorLoad(const DecodedInst*, ElementWidth, bool faultOnFirstOnly);

    void execVle8_v(const DecodedInst*);
    void execVle16_v(const DecodedInst*);
    void execVle32_v(const DecodedInst*);
    void execVle64_v(const DecodedInst*);
    void execVle128_v(const DecodedInst*);
    void execVle256_v(const DecodedInst*);
    void execVle512_v(const DecodedInst*);
    void execVle1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorStore(const DecodedInst*, ElementWidth);

    void execVse8_v(const DecodedInst*);
    void execVse16_v(const DecodedInst*);
    void execVse32_v(const DecodedInst*);
    void execVse64_v(const DecodedInst*);
    void execVse128_v(const DecodedInst*);
    void execVse256_v(const DecodedInst*);
    void execVse512_v(const DecodedInst*);
    void execVse1024_v(const DecodedInst*);

    void execVlm_v(const DecodedInst*);
    void execVsm_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorLoadWholeReg(const DecodedInst*, ElementWidth);

    void execVlre8_v(const DecodedInst*);
    void execVlre16_v(const DecodedInst*);
    void execVlre32_v(const DecodedInst*);
    void execVlre64_v(const DecodedInst*);
    void execVlre128_v(const DecodedInst*);
    void execVlre256_v(const DecodedInst*);
    void execVlre512_v(const DecodedInst*);
    void execVlre1024_v(const DecodedInst*);

    [[nodiscard]]
    bool vectorStoreWholeReg(const DecodedInst*);

    void execVs1r_v(const DecodedInst*);
    void execVs2r_v(const DecodedInst*);
    void execVs4r_v(const DecodedInst*);
    void execVs8r_v(const DecodedInst*);

    void execVle8ff_v(const DecodedInst*);
    void execVle16ff_v(const DecodedInst*);
    void execVle32ff_v(const DecodedInst*);
    void execVle64ff_v(const DecodedInst*);
    void execVle128ff_v(const DecodedInst*);
    void execVle256ff_v(const DecodedInst*);
    void execVle512ff_v(const DecodedInst*);
    void execVle1024ff_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorLoadStrided(const DecodedInst*, ElementWidth);

    void execVlse8_v(const DecodedInst*);
    void execVlse16_v(const DecodedInst*);
    void execVlse32_v(const DecodedInst*);
    void execVlse64_v(const DecodedInst*);
    void execVlse128_v(const DecodedInst*);
    void execVlse256_v(const DecodedInst*);
    void execVlse512_v(const DecodedInst*);
    void execVlse1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorStoreStrided(const DecodedInst*, ElementWidth);

    void execVsse8_v(const DecodedInst*);
    void execVsse16_v(const DecodedInst*);
    void execVsse32_v(const DecodedInst*);
    void execVsse64_v(const DecodedInst*);
    void execVsse128_v(const DecodedInst*);
    void execVsse256_v(const DecodedInst*);
    void execVsse512_v(const DecodedInst*);
    void execVsse1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorLoadIndexed(const DecodedInst*, ElementWidth);

    void execVloxei8_v(const DecodedInst*);
    void execVloxei16_v(const DecodedInst*);
    void execVloxei32_v(const DecodedInst*);
    void execVloxei64_v(const DecodedInst*);
    void execVloxei128_v(const DecodedInst*);
    void execVloxei256_v(const DecodedInst*);
    void execVloxei512_v(const DecodedInst*);
    void execVloxei1024_v(const DecodedInst*);
    void execVluxei8_v(const DecodedInst*);
    void execVluxei16_v(const DecodedInst*);
    void execVluxei32_v(const DecodedInst*);
    void execVluxei64_v(const DecodedInst*);
    void execVluxei128_v(const DecodedInst*);
    void execVluxei256_v(const DecodedInst*);
    void execVluxei512_v(const DecodedInst*);
    void execVluxei1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorStoreIndexed(const DecodedInst*, ElementWidth);

    void execVsoxei8_v(const DecodedInst*);
    void execVsoxei16_v(const DecodedInst*);
    void execVsoxei32_v(const DecodedInst*);
    void execVsoxei64_v(const DecodedInst*);
    void execVsoxei128_v(const DecodedInst*);
    void execVsoxei256_v(const DecodedInst*);
    void execVsoxei512_v(const DecodedInst*);
    void execVsoxei1024_v(const DecodedInst*);
    void execVsuxei8_v(const DecodedInst*);
    void execVsuxei16_v(const DecodedInst*);
    void execVsuxei32_v(const DecodedInst*);
    void execVsuxei64_v(const DecodedInst*);
    void execVsuxei128_v(const DecodedInst*);
    void execVsuxei256_v(const DecodedInst*);
    void execVsuxei512_v(const DecodedInst*);
    void execVsuxei1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorLoadSeg(const DecodedInst*, ElementWidth, unsigned fields,
		       uint64_t stride, bool faultOnFirstOnly);

    void execVlsege8_v(const DecodedInst*);
    void execVlsege16_v(const DecodedInst*);
    void execVlsege32_v(const DecodedInst*);
    void execVlsege64_v(const DecodedInst*);
    void execVlsege128_v(const DecodedInst*);
    void execVlsege256_v(const DecodedInst*);
    void execVlsege512_v(const DecodedInst*);
    void execVlsege1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorStoreSeg(const DecodedInst*, ElementWidth, unsigned fields,
			uint64_t stride);

    void execVssege8_v(const DecodedInst*);
    void execVssege16_v(const DecodedInst*);
    void execVssege32_v(const DecodedInst*);
    void execVssege64_v(const DecodedInst*);
    void execVssege128_v(const DecodedInst*);
    void execVssege256_v(const DecodedInst*);
    void execVssege512_v(const DecodedInst*);
    void execVssege1024_v(const DecodedInst*);

    void execVlssege8_v(const DecodedInst*);
    void execVlssege16_v(const DecodedInst*);
    void execVlssege32_v(const DecodedInst*);
    void execVlssege64_v(const DecodedInst*);
    void execVlssege128_v(const DecodedInst*);
    void execVlssege256_v(const DecodedInst*);
    void execVlssege512_v(const DecodedInst*);
    void execVlssege1024_v(const DecodedInst*);

    void execVsssege8_v(const DecodedInst*);
    void execVsssege16_v(const DecodedInst*);
    void execVsssege32_v(const DecodedInst*);
    void execVsssege64_v(const DecodedInst*);
    void execVsssege128_v(const DecodedInst*);
    void execVsssege256_v(const DecodedInst*);
    void execVsssege512_v(const DecodedInst*);
    void execVsssege1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorLoadSegIndexed(const DecodedInst*, ElementWidth, unsigned fields);

    void execVluxsegei8_v(const DecodedInst*);
    void execVluxsegei16_v(const DecodedInst*);
    void execVluxsegei32_v(const DecodedInst*);
    void execVluxsegei64_v(const DecodedInst*);
    void execVluxsegei128_v(const DecodedInst*);
    void execVluxsegei256_v(const DecodedInst*);
    void execVluxsegei512_v(const DecodedInst*);
    void execVluxsegei1024_v(const DecodedInst*);

    template <typename ELEM_TYPE>
    [[nodiscard]]
    bool vectorStoreSegIndexed(const DecodedInst*, ElementWidth, unsigned fields);

    void execVsuxsegei8_v(const DecodedInst*);
    void execVsuxsegei16_v(const DecodedInst*);
    void execVsuxsegei32_v(const DecodedInst*);
    void execVsuxsegei64_v(const DecodedInst*);
    void execVsuxsegei128_v(const DecodedInst*);
    void execVsuxsegei256_v(const DecodedInst*);
    void execVsuxsegei512_v(const DecodedInst*);
    void execVsuxsegei1024_v(const DecodedInst*);

    void execVloxsegei8_v(const DecodedInst*);
    void execVloxsegei16_v(const DecodedInst*);
    void execVloxsegei32_v(const DecodedInst*);
    void execVloxsegei64_v(const DecodedInst*);
    void execVloxsegei128_v(const DecodedInst*);
    void execVloxsegei256_v(const DecodedInst*);
    void execVloxsegei512_v(const DecodedInst*);
    void execVloxsegei1024_v(const DecodedInst*);

    void execVsoxsegei8_v(const DecodedInst*);
    void execVsoxsegei16_v(const DecodedInst*);
    void execVsoxsegei32_v(const DecodedInst*);
    void execVsoxsegei64_v(const DecodedInst*);
    void execVsoxsegei128_v(const DecodedInst*);
    void execVsoxsegei256_v(const DecodedInst*);
    void execVsoxsegei512_v(const DecodedInst*);
    void execVsoxsegei1024_v(const DecodedInst*);

    void execVlsege8ff_v(const DecodedInst*);
    void execVlsege16ff_v(const DecodedInst*);
    void execVlsege32ff_v(const DecodedInst*);
    void execVlsege64ff_v(const DecodedInst*);
    void execVlsege128ff_v(const DecodedInst*);
    void execVlsege256ff_v(const DecodedInst*);
    void execVlsege512ff_v(const DecodedInst*);
    void execVlsege1024ff_v(const DecodedInst*);

    void execVfadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfadd_vf(unsigned vd, unsigned vs1, unsigned f2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfadd_vf(const DecodedInst*);

    void execVfsub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsub_vf(unsigned vd, unsigned vs1, unsigned f2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfsub_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfrsub_vf(unsigned vd, unsigned vs1, unsigned f2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfrsub_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwadd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfwadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwadd_vf(unsigned vd, unsigned vs1, unsigned f2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfwadd_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwsub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVfwsub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwsub_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfwsub_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwadd_wv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfwadd_wv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwadd_wf(unsigned vd, unsigned vs1, unsigned f2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfwadd_wf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwsub_wv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVfwsub_wv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwsub_wf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfwsub_wf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmadd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmadd_vf(unsigned vd, unsigned f1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmadd_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmadd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfnmadd_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmadd_vf(unsigned vd, unsigned f1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfnmadd_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmsub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmsub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmsub_vf(unsigned vd, unsigned f1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmsub_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmsub_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfnmsub_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmsub_vf(unsigned vd, unsigned f1, unsigned vs2, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfnmsub_vf(const DecodedInst*);

    void execVfmul_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmul_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfmul_vf(const DecodedInst*);

    void execVfdiv_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfdiv_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfdiv_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfrdiv_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfrdiv_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwmul_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfwmul_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwmul_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfwmul_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmacc_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmacc_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmacc_vf(unsigned vd, unsigned vf1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmacc_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmacc_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfnmacc_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmacc_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfnmacc_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmsac_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmsac_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmsac_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfmsac_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmsac_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfnmsac_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfnmsac_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfnmsac_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwmacc_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfwmacc_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwmacc_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfwmacc_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwnmacc_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		     unsigned start, unsigned elems, bool masked);
    void execVfwnmacc_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwnmacc_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		     unsigned start, unsigned elems, bool masked);
    void execVfwnmacc_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwmsac_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfwmsac_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwmsac_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfwmsac_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwnmsac_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		     unsigned start, unsigned elems, bool masked);
    void execVfwnmsac_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwnmsac_vf(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		     unsigned start, unsigned elems, bool masked);
    void execVfwnmsac_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsqrt_v(unsigned vd, unsigned vs1, unsigned group,
		     unsigned start, unsigned elems, bool masked);
    void execVfsqrt_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmerge(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
		 unsigned start, unsigned elems);
    void execVfmerge_vfm(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmv_v_f(unsigned vd, unsigned rs1, unsigned group,
		  unsigned start, unsigned elems);
    void execVfmv_v_f(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfeq_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfeq_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfeq_vf(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfeq_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfne_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfne_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfne_vf(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfne_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmflt_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmflt_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmflt_vf(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmflt_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfle_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfle_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfle_vf(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfle_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfgt_vf(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfgt_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vmfge_vf(unsigned vd, unsigned vs1, unsigned rs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVmfge_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfclass_v(unsigned vd, unsigned vs1, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfclass_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfcvt_xu_f_v(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfcvt_xu_f_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfcvt_x_f_v(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfcvt_x_f_v(const DecodedInst*);

    void execVfcvt_rtz_xu_f_v(const DecodedInst*);

    void execVfcvt_rtz_x_f_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfcvt_f_xu_v(unsigned vd, unsigned vs1, unsigned group,
			  unsigned start, unsigned elems, bool masked);
    void execVfcvt_f_xu_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfcvt_f_x_v(unsigned vd, unsigned vs1, unsigned group,
			 unsigned start, unsigned elems, bool masked);
    void execVfcvt_f_x_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwcvt_xu_f_v(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfwcvt_xu_f_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwcvt_x_f_v(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfwcvt_x_f_v(const DecodedInst*);

    void execVfwcvt_rtz_xu_f_v(const DecodedInst*);

    void execVfwcvt_rtz_x_f_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwcvt_f_xu_v(unsigned vd, unsigned vs1, unsigned group,
		       unsigned start, unsigned elems, bool masked);
    void execVfwcvt_f_xu_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwcvt_f_x_v(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfwcvt_f_x_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwcvt_f_f_v(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfwcvt_f_f_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfncvt_xu_f_w(unsigned vd, unsigned vs1, unsigned group,
		       unsigned start, unsigned elems, bool masked);
    void execVfncvt_xu_f_w(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfncvt_x_f_w(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfncvt_x_f_w(const DecodedInst*);

    void execVfncvt_rtz_xu_f_w(const DecodedInst*);

    void execVfncvt_rtz_x_f_w(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfncvt_f_xu_w(unsigned vd, unsigned vs1, unsigned group,
		       unsigned start, unsigned elems, bool masked);
    void execVfncvt_f_xu_w(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfncvt_f_x_w(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfncvt_f_x_w(const DecodedInst*);

    void vfncvtBfloat16ToOfp8(unsigned vd, unsigned vs1, unsigned group,
                              unsigned start, unsigned elems, bool masked,
                              bool e4m3, bool saturate);

    template<typename ELEM_TYPE>
    void vfncvt_f_f_w(unsigned vd, unsigned vs1, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfncvt_f_f_w(const DecodedInst*);
    void execVfncvt_rod_f_f_w(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfredusum_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfredusum_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfredosum_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfredosum_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfredmin_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfredmin_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfredmax_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfredmax_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwredusum_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfwredusum_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfwredosum_vs(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		      unsigned start, unsigned elems, bool masked);
    void execVfwredosum_vs(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfrsqrt7_v(unsigned vd, unsigned vs1, unsigned group,
		    unsigned start, unsigned elems, bool masked);
    void execVfrsqrt7_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfrec7_v(unsigned vd, unsigned vs1, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfrec7_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmin_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVfmin_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmin_vf(unsigned vd, unsigned vs1, unsigned fs2, unsigned group,
		 unsigned start, unsigned elems, bool masked);
    void execVfmin_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmax_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVfmax_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfmax_vf(unsigned vd, unsigned vs1, unsigned fs2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVfmax_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsgnj_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfsgnj_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsgnj_vf(unsigned vd, unsigned vs1, unsigned fs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfsgnj_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsgnjn_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfsgnjn_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsgnjn_vf(unsigned vd, unsigned vs1, unsigned fs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfsgnjn_vf(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsgnjx_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfsgnjx_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vfsgnjx_vf(unsigned vd, unsigned vs1, unsigned fs2, unsigned group,
		   unsigned start, unsigned elems, bool masked);
    void execVfsgnjx_vf(const DecodedInst*);

    void execVandn_vv(const DecodedInst*);
    void execVandn_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vbrev_v(unsigned vd, unsigned vs1, unsigned group,
		unsigned start, unsigned elems, bool masked);
    void execVbrev_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vbrev8_v(unsigned vd, unsigned vs1, unsigned group,
		unsigned start, unsigned elems, bool masked);
    void execVbrev8_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrev8_v(unsigned vd, unsigned vs1, unsigned group,
		unsigned start, unsigned elems, bool masked);
    void execVrev8_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vclz_v(unsigned vd, unsigned vs1, unsigned group,
		unsigned start, unsigned elems, bool masked);
    void execVclz_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vctz_v(unsigned vd, unsigned vs1, unsigned group,
		unsigned start, unsigned elems, bool masked);
    void execVctz_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vcpop_v(unsigned vd, unsigned vs1, unsigned group,
		 unsigned start, unsigned elems, bool masked);
    void execVcpop_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrol_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVrol_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vrol_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVrol_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vror_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVror_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vror_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVror_vx(const DecodedInst*);
    void execVror_vi(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwsll_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
		  unsigned start, unsigned elems, bool masked);
    void execVwsll_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwsll_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                  unsigned start, unsigned elems, bool masked);
    void execVwsll_vx(const DecodedInst*);
    void execVwsll_vi(const DecodedInst*);

    void execVclmul_vv(const DecodedInst*);
    void execVclmul_vx(const DecodedInst*);
    void execVclmulh_vv(const DecodedInst*);
    void execVclmulh_vx(const DecodedInst*);
    void execVghsh_vv(const DecodedInst*);
    void execVgmul_vv(const DecodedInst*);
    void execVaesdf_vv(const DecodedInst*);
    void execVaesdf_vs(const DecodedInst*);
    void execVaesef_vv(const DecodedInst*);
    void execVaesef_vs(const DecodedInst*);
    void execVaesem_vv(const DecodedInst*);
    void execVaesem_vs(const DecodedInst*);
    void execVaesdm_vv(const DecodedInst*);
    void execVaesdm_vs(const DecodedInst*);
    void execVaeskf1_vi(const DecodedInst*);
    void execVaeskf2_vi(const DecodedInst*);
    void execVaesz_vs(const DecodedInst*);
    void execVsha2ms_vv(const DecodedInst*);
    void execVsha2ch_vv(const DecodedInst*);
    void execVsha2cl_vv(const DecodedInst*);
    void execVsm4k_vi(const DecodedInst*);
    void execVsm4r_vv(const DecodedInst*);
    void execVsm4r_vs(const DecodedInst*);
    void execVsm3me_vv(const DecodedInst*);
    void execVsm3c_vi(const DecodedInst*);

    void execAes32dsi(const DecodedInst*);
    void execAes32dsmi(const DecodedInst*);
    void execAes32esi(const DecodedInst*);
    void execAes32esmi(const DecodedInst*);
    void execAes64ds(const DecodedInst*);
    void execAes64dsm(const DecodedInst*);
    void execAes64es(const DecodedInst*);
    void execAes64esm(const DecodedInst*);
    void execAes64im(const DecodedInst*);
    void execAes64ks1i(const DecodedInst*);
    void execAes64ks2(const DecodedInst*);
    void execSha256sig0(const DecodedInst*);
    void execSha256sig1(const DecodedInst*);
    void execSha256sum0(const DecodedInst*);
    void execSha256sum1(const DecodedInst*);
    void execSha512sig0h(const DecodedInst*);
    void execSha512sig0l(const DecodedInst*);
    void execSha512sig1h(const DecodedInst*);
    void execSha512sig1l(const DecodedInst*);
    void execSha512sum0r(const DecodedInst*);
    void execSha512sum1r(const DecodedInst*);
    void execSha512sig0(const DecodedInst*);
    void execSha512sig1(const DecodedInst*);
    void execSha512sum0(const DecodedInst*);
    void execSha512sum1(const DecodedInst*);
    void execSm3p0(const DecodedInst*);
    void execSm3p1(const DecodedInst*);
    void execSm4ed(const DecodedInst*);
    void execSm4ks(const DecodedInst*);

    // Dot product (non standard) extension
    void execVqdot_vv(const DecodedInst*);
    void execVqdot_vx(const DecodedInst*);
    void execVqdotu_vv(const DecodedInst*);
    void execVqdotu_vx(const DecodedInst*);
    void execVqdotsu_vv(const DecodedInst*);
    void execVqdotsu_vx(const DecodedInst*);
    void execVqdotus_vx(const DecodedInst*);

    // Vector zip/unzip
    template<typename ELEM_TYPE>
    void vzip_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, bool masked);
    void execVzip_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vunzip_v(unsigned vd, unsigned vs1, unsigned group, unsigned start,
                   unsigned elems, bool masked, unsigned offset);
    void execVunzip_v(const DecodedInst*, unsigned offset); // Code common to vunzipe.v/vunsipo.v
    void execVunzipe_v(const DecodedInst*);
    void execVunzipo_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vpaire_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVpaire_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vpairo_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVpairo_vv(const DecodedInst*);

    // Vector absolute difference.
    template<typename ELEM_TYPE>
    void vabs_v(unsigned vd, unsigned vs1, unsigned group,
                unsigned start, unsigned elems, bool masked);
    void execVabs_v(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vabd_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVabd_vv(const DecodedInst*);
    void execVabdu_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vabd_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                 unsigned start, unsigned elems, bool masked);
    void execVabd_vx(const DecodedInst*);
    void execVabdu_vx(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwabda_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwabda_vv(const DecodedInst*);
    void execVwabdau_vv(const DecodedInst*);

    template<typename ELEM_TYPE>
    void vwabda_vx(unsigned vd, unsigned vs1, ELEM_TYPE e2, unsigned group,
                   unsigned start, unsigned elems, bool masked);
    void execVwabda_vx(const DecodedInst*);
    void execVwabdau_vx(const DecodedInst*);

    void execSinval_vma(const DecodedInst*);
    void execSfence_w_inval(const DecodedInst*);
    void execSfence_inval_ir(const DecodedInst*);

    void execCbo_clean(const DecodedInst*);
    void execCbo_flush(const DecodedInst*);
    void execCbo_inval(const DecodedInst*);
    void execCbo_zero(const DecodedInst*);
    void execPrefetch_i(const DecodedInst*);
    void execPrefetch_r(const DecodedInst*);
    void execPrefetch_w(const DecodedInst*);

    void execWrs_nto(const DecodedInst*);
    void execWrs_sto(const DecodedInst*);

    void execHfence_vvma(const DecodedInst*);
    void execHfence_gvma(const DecodedInst*);
    void execHlv_b(const DecodedInst*);
    void execHlv_bu(const DecodedInst*);
    void execHlv_h(const DecodedInst*);
    void execHlv_hu(const DecodedInst*);
    void execHlv_w(const DecodedInst*);
    void execHlvx_hu(const DecodedInst*);
    void execHlvx_wu(const DecodedInst*);
    void execHsv_b(const DecodedInst*);
    void execHsv_h(const DecodedInst*);
    void execHsv_w(const DecodedInst*);
    void execHlv_wu(const DecodedInst*);
    void execHlv_d(const DecodedInst*);
    void execHsv_d(const DecodedInst*);
    void execHinval_vvma(const DecodedInst*);
    void execHinval_gvma(const DecodedInst*);

    // zicond
    void execCzero_eqz(const DecodedInst*);
    void execCzero_nez(const DecodedInst*);

    // Zcb
    void execC_zext_h(const DecodedInst*);

    // Zfa
    void execFcvtmod_w_d(const DecodedInst*);
    void execFli_h(const DecodedInst*);
    void execFli_s(const DecodedInst*);
    void execFli_d(const DecodedInst*);
    void execFleq_h(const DecodedInst*);
    void execFleq_s(const DecodedInst*);
    void execFleq_d(const DecodedInst*);
    void execFltq_h(const DecodedInst*);
    void execFltq_s(const DecodedInst*);
    void execFltq_d(const DecodedInst*);
    void execFmaxm_h(const DecodedInst*);
    void execFmaxm_s(const DecodedInst*);
    void execFmaxm_d(const DecodedInst*);
    void execFminm_h(const DecodedInst*);
    void execFminm_s(const DecodedInst*);
    void execFminm_d(const DecodedInst*);
    void execFmvh_x_d(const DecodedInst*);
    void execFmvp_d_x(const DecodedInst*);
    void execFround_h(const DecodedInst*);
    void execFround_s(const DecodedInst*);
    void execFround_d(const DecodedInst*);
    void execFroundnx_h(const DecodedInst*);
    void execFroundnx_s(const DecodedInst*);
    void execFroundnx_d(const DecodedInst*);

    // Zfbfmin
    void execFcvt_bf16_s(const DecodedInst*);
    void execFcvt_s_bf16(const DecodedInst*);

    // Zvfbfmin
    void execVfncvtbf16_f_f_w(const DecodedInst*);
    void vfncvtOfp8ToBfloat16(unsigned vd, unsigned vs1, unsigned group, unsigned start,
                              unsigned elems, bool masked, bool e4m3);
    void execVfwcvtbf16_f_f_v(const DecodedInst*);

    // Zfbfmin
    void execVfwmaccbf16_vv(const DecodedInst*);
    void execVfwmaccbf16_vf(const DecodedInst*);

    // Zvfofp8min    
    void execVfncvtbf16_sat_f_f_w(const DecodedInst*);
    void vfncvt_f_f_q(const DecodedInst*, bool sat);
    void execVfncvt_f_f_q(const DecodedInst*);
    void execVfncvt_sat_f_f_q(const DecodedInst*);

    // Zacas
    void execAmocas_w(const DecodedInst*);
    void execAmocas_d(const DecodedInst*);
    void execAmocas_q(const DecodedInst*);

    // Zalasr
    void execLb_aq(const DecodedInst*);
    void execLh_aq(const DecodedInst*);
    void execLw_aq(const DecodedInst*);
    void execLd_aq(const DecodedInst*);
    void execSb_rl(const DecodedInst*);
    void execSh_rl(const DecodedInst*);
    void execSw_rl(const DecodedInst*);
    void execSd_rl(const DecodedInst*);

    // Zilx
    template<typename LOAD_TYPE>
    void execZilxLoad(const DecodedInst*, bool doScale, bool zextIndex); // Helper to execZilx.
    void execZilx(const DecodedInst*);

    // Zimop
    void execMop_r(const DecodedInst*);
    void execMop_rr(const DecodedInst*);

    // Zcmop
    void execCmop(const DecodedInst*);

    // Zicfilp
    void execLpad(const DecodedInst*);

    // Zicfiss
    void execSspush(const DecodedInst*, unsigned regNum);
    void execSspopchk(const DecodedInst*, unsigned regNum);
    void execSsrdp(const DecodedInst*);
    void execSsamoswap_w(const DecodedInst*);
    void execSsamoswap_d(const DecodedInst*);

    // Smcsps and Sscsps
    void mcspspush();
    void mcspspop();
    void scspspush();
    void scspspop();
    void execMcspspush(const DecodedInst*);
    void execMcspspop(const DecodedInst*);
    void execScspspush(const DecodedInst*);
    void execScspspop(const DecodedInst*);

    // Smip and Ssip
    void execMipopret(const DecodedInst*);
    void execSipopret(const DecodedInst*);

    // Ssctr
    void execSctrclr(const DecodedInst*);

    // Zvtbase
    void execMsettn(const DecodedInst*);
    void execMsettm(const DecodedInst*);
    void execMsettk(const DecodedInst*);
    void execMsetmtypei(const DecodedInst*);
    void execMsetmtype(const DecodedInst*);

    /// Helper to execMsetmtype*: Set VL to 0 and VTYPE/MTYPE to the given values
    /// adjusted according to the msetmtype[i] rules of the Zvt spec. Return true on
    /// success. Return false without changing any state if the resulting configuration
    /// is illegal and the vector unit is configured to trap on an illegal VTYPE (instead
    /// of setting VTYPE.VILL): caller must take an illegal instruction trap.
    bool msetmtype(URV mtypeVal, URV vtypeVal);

    /// Zvt: The vset[i]vl[i] instructions write zero to the MTYPE CSR. No-op if Zvtbase
    /// is not enabled.
    void clearMtype();

    // Zvt load/store tile subset to memory.
    void execVtle8(const DecodedInst*);
    void execVtle16(const DecodedInst*);
    void execVtle32(const DecodedInst*);
    void execVtle64(const DecodedInst*);
    void execVtse8(const DecodedInst*);
    void execVtse16(const DecodedInst*);
    void execVtse32(const DecodedInst*);
    void execVtse64(const DecodedInst*);

    /// Return true if tile moves, loads, and stores with the given tile element width
    /// (in bits) are supported: TEW=32 by Zvtbase, TEW=8 by Zvt8e, TEW=16 by Zvt16e, and
    /// TEW=64 by Zvt64e.
    bool isZvtTewSupported(unsigned tewBits) const;

    /// Return true if the given SEW (in bits) and TWIDEN (1, 2, or 4) combination is
    /// supported by one of the implemented Zvt extensions: 32/1 (Zvtbase), 8/1 (Zvt8e),
    /// 16/1 (Zvt16e), 64/1 (Zvt64e), 8/4 (Zvti8i32mm, Zvtofp8fmm), and 16/2 (Zvtfp16fmm,
    /// Zvtbf16fmm). All other combinations are reserved.
    bool isZvtSewTwidenSupported(unsigned sewBits, unsigned twiden) const;

    /// Return true if it is legal to execute a Zvt tile load/store instruction
    /// with the given element width.
    bool isLegalTileLdSt(ElementWidth eew);

    /// Helper to execVtle*: Load tile subset from memory. Return true on success and
    /// false on exception/trigger.
    template <typename ELEM_TYPE>
    bool tileLoad(const DecodedInst* di);

    /// Helper to execVtse*: Store tile subset to memory. Return true on success and
    /// false on exception/trigger.
    template <typename ELEM_TYPE>
    bool tileStore(const DecodedInst* di);

    // Zvt move tile subset between tile state and vector registers.
    void execVtmv_v_t(const DecodedInst*);
    void execVtmv_t_v(const DecodedInst*);

    /// Return true if it is legal to execute a Zvt tile move (vtmv.v.t/vtmv.t.v)
    /// instruction with the given vector register operand. Take an illegal
    /// instruction trap and return false if not legal.
    bool checkTileMove(const DecodedInst* di, unsigned vecReg);

    /// Helper to execVtmv_v_t: Move tile subset to vector register group.
    template <typename ELEM_TYPE>
    void vtmv_v_t(unsigned vd, uint64_t tss, unsigned group);

    /// Helper to execVtmv_t_v: Move vector register group to tile subset. Return
    /// true if a tile element was written.
    template <typename ELEM_TYPE>
    bool vtmv_t_v(unsigned vs2, uint64_t tss, unsigned group);

    // Zvt matrix tile-zero.
    void execVtzero(const DecodedInst*);

    // Zvt context discard: Set MSTATUS.MS (and VSSTATUS.MS if V=1) to Initial.
    void execVtdiscard(const DecodedInst*);

    // Zvti8i32mm integer matrix multiply.
    void execVtmmu_tvv(const DecodedInst*);
    void execVtmms_tvv(const DecodedInst*);

    /// Return true if it is legal to execute a Zvt matrix arithmetic instruction with
    /// the given operands and the current vtype/mtype; otherwise, take an illegal
    /// instruction trap and return false. Required SEW and TWIDEN are given.
    bool checkMatmul(const DecodedInst* di, unsigned sewBits, unsigned twiden);

    /// Set the elements of the given tile outside [0, tm-1] x [0, tn-1] to all ones if
    /// the tail-agnostic policy is all-ones. Leave them undisturbed otherwise.
    template <typename ELEM_TYPE>
    void tileTail(unsigned tile, unsigned tm, unsigned tn);

    /// Helper to execVtmm*: Integer matrix multiply-accumulate C += A^T * B where C
    /// is a TEW=32 tile and A (vs2) and B (vs1) hold tk rows of 8-bit elements.
    template <typename A_TYPE, typename B_TYPE>
    void vtmmInt(unsigned tile, unsigned vs2, unsigned vs1);

    /// Common code for vtmmu.tvv and vtmms.tvv.
    void execVtmmInt(const DecodedInst* di, bool signedA);

    // Zvt floating point matrix multiply.
    void execVtfmm_tvv(const DecodedInst*);
    void execVtfmm_alt_tvv(const DecodedInst*);

    /// Common code for vtfmm.tvv and vtfmm.alt.tvv.
    void execVtfmm(const DecodedInst* di, bool alt);

    /// Helper to execVtfmm: C += A^T * B for SEW <= 16. Products are combined using
    /// RVBNA (with n = KMAX) and the result is added to the FP32 accumulator rounding
    /// to odd. FT is the format (BFloat16 or Float16) of the multiplicands given to
    /// RVBNA. If ofp8 is true, the 8-bit multiplicands are OCP FP8 (E4M3 if aE4m3/bE4m3
    /// is true and E5M2 otherwise) and are passed to RVBNA in their native encoding.
    template <typename FT>
    void vtfmmBna(unsigned tile, unsigned vs2, unsigned vs1, bool ofp8, bool aE4m3,
                  bool bE4m3);

    /// Helper to execVtfmm: C += A^T * B for SEW >= 32 (FT is float or double).
    /// Products are rounded to TEW bits then added to the accumulator using the
    /// rounding mode in FRM.
    template <typename FT>
    void vtfmmIeee(unsigned tile, unsigned vs2, unsigned vs1);

    /// Helper to execVtzero: Zero the tm by tn sub-matrix of the given tile, where
    /// tn = min(vl, ETE). Tile elements outside that sub-matrix (tail) are set to all
    /// ones if the tail-agnostic policy is all-ones; otherwise they are left
    /// undisturbed. Return true if any tile element was written.
    template <typename ELEM_TYPE>
    bool vtzero(unsigned tile);

    /// Smctr/Ssctr: called once per instruction from every top-level execution loop
    /// (untilAddress/simpleRunWithLimit/simpleRunNoLimit/singleStep), only for an
    /// instruction that has just actually retired without trapping. Derives the
    /// transfer type (ctrTransferType), checks qualification (ctrQualifies), and if
    /// qualified records the transfer (recordCtrTransfer). A no-op for any instruction
    /// that is not a branch (di.isBranch() == false) and for anything executed in
    /// Debug Mode (spec L472). Trap/trap-return recording (TYPE 1/2/3) is NOT reached
    /// through this entry point -- Hart::initiateTrap/execMret/execSret/execMnret instead
    /// call ctrRecordTrapEntry/ctrRecordTrapReturn directly, which implement their own
    /// analogous (but not identical -- see their own doc comments) qualification logic and
    /// call recordCtrTransfer directly, bypassing this ordinary-retirement-only hook.
    void maybeRecordCtrTransfer(const DecodedInst& di);

    /// Derive the Smctr/Ssctr ctrdata.TYPE (smctr.adoc L580-595/L605-624) of a retired
    /// branch instruction, using only the already-implemented DecodedInst
    /// isCall()/isReturn()/isCoroutineSwap()/isBranchToRegister()/isConditionalBranch()
    /// helpers plus lastBranchTaken_. Caller (maybeRecordCtrTransfer) must have already
    /// confirmed di.isBranch().
    unsigned ctrTransferType(const DecodedInst& di) const;

    /// Return true iff a control transfer of the given TYPE, executed in privilege
    /// mode pm (virt true iff that mode is the VS/VU virtualized flavor), is qualified
    /// for CTR recording (smctr.adoc L11/L439-L444/L472): not in Debug Mode, the mode's
    /// enable bit is set (ctrRecordingEnabled), the type is not inhibited
    /// (ctrTypeInhibited), and sctrstatus.FROZEN is not set (ctrFrozen). Self-contained
    /// (re-checks Debug Mode itself) so its only caller, maybeRecordCtrTransfer, is correct
    /// on its own without relying on its own caller having already excluded Debug Mode.
    /// Note: ctrRecordTrapEntry/ctrRecordTrapReturn do NOT call this function -- their
    /// qualification rules differ from the ordinary-retirement case (separate source/target
    /// enable states, RAS-emulation, external-trap opt-in), so they re-implement the
    /// Debug-Mode/type-inhibit/FROZEN checks directly rather than through this helper.
    bool ctrQualifies(unsigned type, PrivilegeMode pm, bool virt) const;

    /// Return true iff CTR recording is enabled for privilege mode pm/virt, per
    /// smctr.adoc L495: mctrctl.M for M-mode, sctrctl.S for HS-mode, sctrctl.U (same
    /// shared storage) for U-mode, vsctrctl.S for VS-mode, vsctrctl.U for VU-mode. The
    /// HS/U (non-virtual) case reads SCTRCTL and falls back to MCTRCTL (tied storage), so
    /// either of Smctr/Ssctr enabled alone still makes these bits readable.
    bool ctrRecordingEnabled(PrivilegeMode pm, bool virt) const;

    /// Return true iff the active xctrctl (the same mctrctl/sctrctl/vsctrctl selection rule
    /// as ctrRecordingEnabled: MCTRCTL for M-mode, SCTRCTL falling back to MCTRCTL for
    /// HS/U non-virtual, VSCTRCTL for VS/VU) has its RASEMU bit (bit 7) set, per
    /// smctr.adoc L689. While this is true, maybeRecordCtrTransfer's recording algorithm
    /// switches to RAS-emulation mode (L691-L696): calls still push normally, returns pop,
    /// co-routine swaps overwrite entry 0 in place, every other type is simply not
    /// recorded, and the transfer-type filter bits / external-trap-enable bits are
    /// ignored entirely (not evaluated at all).
    bool ctrRasEmulationActive(PrivilegeMode pm, bool virt) const;

    /// Return true iff the active xctrctl's RASEMU bit is set, selecting the register the
    /// same way ctrTypeInhibited does (VSCTRCTL when virt is true -- i.e. either side of a
    /// trap/trap-return transition is VS/VU, per smctr.adoc L498's OR-rule -- else
    /// mctrctl/sctrctl's shared (tied) storage, read via SCTRCTL and falling back to
    /// MCTRCTL so either of Smctr/Ssctr enabled alone still makes this field readable).
    /// This is ctrRecordTrapEntry/ctrRecordTrapReturn's counterpart of
    /// ctrRasEmulationActive(pm, virt): while it is true, smctr.adoc L695 unconditionally
    /// inhibits every transfer type other than call/return/co-routine-swap (TYPE 8/9/12/13),
    /// so trap entries (TYPE 1/2) and trap returns (TYPE 3) are never recorded regardless
    /// of their own type-filter/external-trap-enable bits.
    bool ctrRasEmulationActiveForFilter(bool virt) const;

    /// Return true iff the given ctrdata.TYPE is inhibited from being recorded in the
    /// currently-relevant mode (smctr.adoc L498: use vsctrctl's filter-bit copy when
    /// virt is true, else mctrctl/sctrctl's shared (tied) copy, read via SCTRCTL and
    /// falling back to MCTRCTL so either of Smctr/Ssctr enabled alone still makes this
    /// field readable), per the type-to-inhibit-bit table at smctr.adoc L557b/L580-624.
    /// TYPE 4 (not-taken branch) has inverted polarity: inhibited unless NTBREN is set.
    /// Returns true (inhibited) for any type value outside the defined table.
    bool ctrTypeInhibited(unsigned type, bool virt) const;

    /// Return true iff sctrstatus.FROZEN is set (smctr.adoc L251/L728). SCTRSTATUS is
    /// not per-mode: this applies uniformly regardless of pm/virt.
    bool ctrFrozen() const;

    /// Return true iff the freeze-arming bit (LCOFIFRZ if lcofi, else BPFRZ) of the
    /// xctrctl register owning the given trap TARGET is set (smctr.adoc L720-L752):
    /// mctrctl for targetMode==Machine, sctrctl (falling back to mctrctl's tied storage)
    /// for targetMode==Supervisor/!targetVirt (HS), vsctrctl for
    /// targetMode==Supervisor/targetVirt (VS, only meaningful when isRvh()). Returns
    /// false for any other targetMode (freeze-arming is only defined for M/HS/VS trap
    /// targets).
    bool ctrFreezeArmed(PrivilegeMode targetMode, bool targetVirt, bool lcofi) const;

    /// Advance CtrCycleCounter by one cycle if CTR is "active" (smctr.adoc L638: the
    /// current privilege mode is enabled for recording and CTR is not frozen). Called
    /// from every site that already advances cycleCount_ (mcycle) by one, so
    /// CtrCycleCounter tracks mcycle's own per-cycle rate exactly. Debug Mode is
    /// additionally excluded here, mirroring ctrQualifies/maybeRecordCtrTransfer's own
    /// unconditional Debug Mode override (smctr.adoc L472): nothing about CTR recording
    /// is active while in Debug Mode, so the elapsed-cycle counter that feeds a CTR
    /// record's CC field should not advance then either.
    void advanceCtrCycleCounter();

    /// Record one qualified CTR transfer (smctr.adoc L13/L446/L446b/L448): pushes a new
    /// FIFO entry at logical entry 0 via CsRegs::ctrPushEntry, which owns
    /// ctrEntries_/WRPTR directly so Hart never reaches into CsRegs's private backing
    /// store. misp (branch misprediction) is unimplemented and always false in this
    /// build. Also the stable entry point ctrRecordTrapEntry/ctrRecordTrapReturn call
    /// directly for trap/trap-return recording, independent of maybeRecordCtrTransfer's
    /// ordinary-instruction candidate logic. rasemuCall (default false) is set true only
    /// by maybeRecordCtrTransfer's RAS-emulation call-push site (smctr.adoc L722-723):
    /// see CsRegs::ctrPushEntry's doc comment for why that forces CCV=0.
    void recordCtrTransfer(unsigned type, URV sourcePc, URV targetPc, bool misp,
                            bool rasemuCall = false);

    /// Return true iff an external trap (smctr.adoc L507: enabled-source/disabled-target
    /// trap) from source/sourceVirt to target/targetVirt is opted into recording, per the
    /// External Trap Enable Requirements table (smctr.adoc L519-532): the target mode's own
    /// xTE bit (mctrctl.MTE for M, sctrctl.STE for HS, vsctrctl.STE for VS) AND every
    /// intervening mode's xTE bit (a mode strictly more privileged than source and strictly
    /// less privileged than target) must all be set. Returns false for any (source,target)
    /// pair not in that table (traps only ever raise privilege, so only the eight listed
    /// pairs are architecturally reachable here).
    bool ctrExternalTrapEnabled(PrivilegeMode source, bool sourceVirt,
                                 PrivilegeMode target, bool targetVirt) const;

    /// Record (or correctly suppress) a trap-entry CTR transfer (TYPE 1 Exception or TYPE 2
    /// Interrupt), per the Trap and Trap Return Recording table (smctr.adoc L463-488) and the
    /// External Traps section (smctr.adoc L505-553): both source/target enabled records
    /// normally; source-enabled/target-disabled is an external trap, recorded with
    /// ctrtarget.PC forced to 0 only if ctrExternalTrapEnabled() allows it (and, per L548,
    /// without consulting EXCINH/INTRINH at all); source-disabled/target-enabled records with
    /// ctrsource.PC forced to 0; both-disabled records nothing. Called from
    /// Hart::initiateTrap after the trap handler's entry PC (targetPc) has been finalized.
    /// Self-contained: re-checks Debug Mode (smctr.adoc L472) itself.
    void ctrRecordTrapEntry(bool interrupt, PrivilegeMode origMode, bool origVirt,
                             PrivilegeMode nextMode, bool nextVirt,
                             URV sourcePc, URV targetPc);

    /// Record (or correctly suppress) a trap-RETURN CTR transfer (TYPE 3), per the Trap and
    /// Trap Return Recording table (smctr.adoc L465/L486/L488). srcMode/srcVirt is the trap
    /// handler mode being left (mret/sret/mnret's own privilege mode); tgtMode/tgtVirt is the
    /// mode being returned to. Deliberately asymmetric versus ctrRecordTrapEntry: a
    /// disabled-source trap RETURN is not recorded at all (smctr.adoc L465c/L488), unlike a
    /// disabled-source trap ENTRY, which still gets a ctrsource.PC-zeroed record -- a
    /// disabled-handler's trap return is never partially recorded because there would be no
    /// legitimate source PC to report in the first place (the mode doing the returning was
    /// never enabled to have its PC exposed). Both-enabled records normally; enabled-source/
    /// disabled-target records with ctrtarget.PC forced to 0 (L465b/L486b). Called from
    /// execMret/execSret/execMnret after the privilege-mode transition has fully committed.
    /// Self-contained: re-checks Debug Mode itself.
    void ctrRecordTrapReturn(PrivilegeMode srcMode, bool srcVirt,
                              PrivilegeMode tgtMode, bool tgtVirt,
                              URV sourcePc, URV targetPc);

    // Zvqwdota8i
    void vqwdotau8_vv(const DecodedInst*, unsigned sgx8, unsigned dgx8);
    void vqwdotau16_vv(const DecodedInst*, unsigned sgx8, unsigned dgx8);
    void execVqwdotau_vv(const DecodedInst*);

    void vqwdotas8_vv(const DecodedInst*, unsigned sgx8, unsigned dgx8);
    void vqwdotas16_vv(const DecodedInst*, unsigned sgx8, unsigned dgx8);
    void execVqwdotas_vv(const DecodedInst*);

    // Zvqwbbdot8i
    void vqwbdotau8_vv(const DecodedInst*, unsigned vs2gx8, unsigned vs1gx8, unsigned dgx8);
    void vqwbdotau16_vv(const DecodedInst*, unsigned vs2gx8, unsigned vs1gx8, unsigned dgx8);
    void execVqwbdotau_vv(const DecodedInst*);

    void vqwbdotas8_vv(const DecodedInst*, unsigned vs2gx8, unsigned vs1gx8, unsigned dgx8);
    void vqwbdotas16_vv(const DecodedInst*, unsigned vs2gx8, unsigned vs1gx8, unsigned dgx8);
    void execVqwbdotas_vv(const DecodedInst*);

    // Zvfbdota32f
    float dotProdReduce(float acc, std::vector<float> prods, bool doTree, bool canonNan,
                        unsigned activeCount);
    void execVfbdota_vv(const DecodedInst*);

    // RVBNA partition-combine helper (round-to-odd) for the 4 methods below. Not used by
    // execVfbdota_vv above: per spec, vfbdota.vv sums products with the dynamic rounding
    // mode instead (see dotProdReduce), never RVBNA/round-to-odd.
    float combinePartitionResultsRTO(float acc, const std::vector<float>& results);

    // Zvfwdota16bf
    void execVfwdota_vv(const DecodedInst*);

    // Zvfqwdota8f
    void execVfqwdota_vv(const DecodedInst*);

    // Zvfqwbdota8f
    void execVfqwbdota_vv(const DecodedInst*);

    // Zvfwbdota16bf
    void execVfwbdota_vv(const DecodedInst*);

  private:

    // We model non-blocking load buffer in order to undo load
    // effects after an imprecise load exception.
    struct LoadInfo
    {
      LoadInfo() = default;

      LoadInfo(unsigned size, uint64_t addr, unsigned regIx, uint64_t prev,
	       bool isWide, unsigned tag, bool fp)
	: size_(size), addr_(addr), regIx_(regIx), tag_(tag), prevData_(prev),
	  valid_(true), wide_(isWide), fp_(fp)
      { }

      bool isValid() const  { return valid_; }
      void makeInvalid() { valid_ = false; fp_ = false; }

      unsigned size_ = 0;
      uint64_t addr_ = 0;
      unsigned regIx_ = 0;
      unsigned tag_ = 0;
      uint64_t prevData_ = 0;
      bool valid_ = false;
      bool wide_ = false;
      bool fp_ = false;
    };

    // Set the program counter to the given value after clearing the
    // least significant bit.
    void setPc(URV value)
    { pc_ = value & pcMask_; }

    // Clear information changed by instruction execution.
    inline
    void resetExecInfo()
    {
      triggerTripped_ = enteredDebugMode_ = hasInterrupt_ = hasException_ = false;
      criticalErrorStep_ = false;
      ldStTriggerTripped_ = false;
      zeroTvalBreakp_ = false;
      ebreakInstDebug_ = false;
      ldStSize_ = 0;
      lastPriv_ = privMode_;
      lastVirt_ = virtMode_;
      lastDm_ = debugMode_;
      lastBreakpInterruptEnabled_ = sdtrigOn_? isBreakpInterruptEnabled() : false;
      ldStWrite_ = false;
      ldStAtomic_ = false;
      egsConstraint_ = false;
      lastPageMode_ = virtMem_.mode();
      lastVsPageMode_ = virtMem_.vsMode();
      lastPageModeStage2_ = virtMem_.stage2Mode();
      virtMem_.clearExecInfo();
      vecRegs_.clearTraceData();
    }

    void countBasicBlocks(bool newBlock, uint64_t physPc);

    /// Return true if the given instruction transfers control, so that the
    /// next one starts a basic block. Traps do the same (see initiateTrap).
    static bool endsBasicBlock(const DecodedInst& di)
    { return di.isBranch() or di.isXRet() or di.instId() == InstId::mnret; }

    void dumpInitState(const char* tag, uint64_t vaddr, uint64_t paddr);

    /// Enable given extension.
    constexpr void enableExtension(RvExtension ext, bool isEnabled)
    {
      ext_enabled_.set(static_cast<std::size_t>(ext), isEnabled);
    }

    unsigned hartIx_ = 0;        // Hart ix in system, see sysHartIndex method.
    unsigned numHarts_;          // Number of Harts in the system.
    Memory& memory_;

    // Physical memory protection.
    bool pmpEnabled_ = false; // True if one or more pmp register defined.
    PmpManager pmpMgr_;

    PmaManager pmaMgr_;

    IntRegs<URV> intRegs_;       // Integer register file.
    CsRegs<URV> csRegs_;         // Control and status registers.
    FpRegs fpRegs_;              // Floating point registers.
    VecRegs vecRegs_;            // Vector register file.

    ZvtState zvtState_;          // Matrix tile state (Zvt extension).

    Syscall<URV>& syscall_;

    bool forceRounding_ = false;
    RoundingMode forcedRounding_ = RoundingMode::NearestEven;
    bool fsDirtyWithoutFlags_ = false;

    static constexpr bool rv64_ = sizeof(URV)==8; // True if 64-bit base (RV64I).
    std::bitset<static_cast<size_t>(RvExtension::None)> ext_enabled_;

    URV pc_ = 0;                 // Program counter. Incremented by instr fetch.
    URV currPc_ = 0;             // Addr instr being executed (pc_ before fetch).
    URV resetPc_ = 0;            // Pc to use on reset.
    URV stopAddr_ = 0;           // Pc at which to stop the simulator.
    URV pcMask_ = ~URV(1);       // Values are anded with this before being assigned to the program counter.
    bool stopAddrValid_ = false; // True if stopAddr_ is valid.

    URV toHost_ = 0;             // Writing to this PA stops the simulator.
    uint32_t htifDev_ = 0;       // Value at toHost_ + 4
    bool toHostValid_ = false;   // True if toHost_ is valid.

    URV fromHost_ = 0;
    bool fromHostValid_ = false;
    unsigned pendingHtifGetc_ = 0; // Count of pending HTIF get-character requests.

    URV conIo_ = 0;              // Writing a byte to this writes to console.
    bool conIoValid_ = false;    // True if conIo_ is valid.
    bool enableConIn_ = true;

    uint64_t aclintBase_ = 0;
    uint64_t aclintSize_ = 0;
    uint64_t aclintSwStart_ = 0;
    uint64_t aclintSwEnd_ = 0;
    uint64_t aclintMtimeCmpStart_ = 0;
    uint64_t aclintMtimeCmpEnd_ = 0;
    uint64_t aclintMtimeStart_ = 0;
    uint64_t aclintMtimeEnd_ = 0;
    uint64_t aclintAlarm_ = ~uint64_t(0); // Interrupt when timer >= this
    uint64_t aclintAdjustTimeCmp_ = 0;  // Set to 10000 to reduce freq of Linux timer interrupts
    bool aclintSiOnReset_ = false;
    bool aclintDeliverInterrupts_ = true;
    std::function<Hart<URV>*(unsigned ix)> indexToHart_ = nullptr;

    // Simple interrupt generator registers: version, platform interrupts, guest interrupts.
    static constexpr uint64_t intGenVersionOffset_ = 0;
    static constexpr uint64_t intGenPlatformOffset_ = 4;
    static constexpr uint64_t intGenGuestOffset_ = 8;
    // Bits of the platform-interrupt register that select MEIP, SEIP, MSIP and SSIP.
    static constexpr uint32_t intGenPlatformSelect_ = (1 << 11) | (1 << 9) | (1 << 3) | (1 << 1);
    uint64_t intGenBase_ = 0;
    uint64_t intGenSize_ = 0;   // Region size: zero if there is no interrupt generator.

    // Non-zero bits correspond to interrupts in MIP that should be deferred (not taken).
    // This supports the test-bench which would want to synchronize the delivery of
    // interupts with the RTL.
    URV deferredInterrupts_ = 0;

    // Counterpart of deferredInterrupts_ for NMIs.
    uint64_t deferredNmis_ = 0;

    URV nmiPc_ = 0;             // Non-maskable interrupt handler.
    URV nmiExceptionPc_ = 0;    // Handler for exceptions during non-maskable interrupts.
    bool nmiPending_ = false;
    std::set<URV> pendingNmis_;

    URV trapCause_ = 0;   // Valid if hasException_ or hasInterupt_.

    // These must be cleared before each instruction when triggers enabled.
    bool hasException_ = false;      // True if current inst has an exception.
    bool csrException_ = false;      // True if there is a CSR related exception.
    bool hasInterrupt_ = false;      // True if there is an interrupt.
    bool triggerTripped_ = false;    // True if a trigger trips.
    bool ldStTriggerTripped_ = false; // True if a load/store trigger trips.
    bool zeroTvalBreakp_ = false;    // True while taking a breakpoint with tval 0.

    bool lastBranchTaken_ = false; // Useful for performance counters
    bool misalignedLdSt_ = false;  // Useful for performance counters

    bool misalAtomicCauseAccessFault_ = true;
    bool fetchFromIoPbmtAccessFault_ = false;  // Fetch from PBMT=IO page takes access fault.

    bool csvTrace_ = false;         // Print trace in CSV format.

    bool instrLineTrace_ = false;
    bool dataLineTrace_ = false;
    bool indexedNmi_ = false;        // NMI handler is at a cause-scaled offset when true.

    bool fpLdStCountAsFp_ = false;   // Treat fld/fsd/... as FP instrs in perf counters.
    bool vecLdStCountAsVec_ = false; // Treat vl/vs/... as vector instrs in perf counters.
    bool isZve_ = false;             // True if ISA string includes a Zve* extension.

    unsigned cacheLineSize_ = 64;
    unsigned cacheLineShift_ = 6;

    bool autoIncrementTimer_ = true;
    uint64_t& time_;  // All harts increment this value.
    uint64_t timeDownSample_ = 0;
    uint64_t timeSample_ = 0;

    uint64_t minstret_ = 0;      // Proxy for minstret CSR.
    uint64_t cycleCount_ = 0;    // Proxy for mcycle CSR.
    URV      fcsrValue_ = 0;     // Proxy for FCSR.
    uint64_t execCount_ = 0;     // Absolute executed instruction count.
    uint64_t retireCount_ = 0;   // Similar to minstret, but cannot be disabled.
    uint64_t instCountLim_ = ~uint64_t(0);
    uint64_t retCountLim_ = ~uint64_t(0);
    uint64_t stimecmp_ = 0;      // Value of STIMECMP CSR.
    uint64_t vstimecmp_ = 0;     // Value of VSTIMECMP CSR.
    uint64_t htimedelta_ = 0;    // Value of HTIMEDELTA CSR.
    // Fast-path state for processTimerInterrupt (called every instruction); see there.
    uint64_t nextTimerDeadline_ = 0;   // time_ at/after which a timer MIP bit may flip.
    bool timerStateStale_ = true;      // A timer input changed; force a full re-eval.
    uint64_t lastTimerEvalTime_ = 0;   // time_ at the last full timer evaluation.
    uint64_t exceptionCount_ = 0;
    uint64_t interruptCount_ = 0;   // Including non-maskable interrupts.
    uint64_t nmiCount_ = 0;
    uint64_t consecIllCount_ = 0;   // Count of consecutive illegal instr traps.
    uint64_t execCountLastIll_ = 0; // Value of execCount_ at last illegal instr trap.
    uint64_t lrCount_ = 0;    // Count of dispatched load-reserve instructions.
    uint64_t lrSuccess_ = 0;  // Count of successful LR (reservation acquired).
    uint64_t scCount_ = 0;    // Count of dispatched store-conditional instructions.
    uint64_t scSuccess_ = 0;  // Count of successful SC (store accomplished).
    unsigned lrResSize_ = sizeof(URV); // LR reservation size.
    bool keepReservOnScException_ = false; // Keep reservation on SC.W/D exception.

    bool instFreq_ = false;         // Collection instruction frequencies.
    bool enableCounters_ = false;   // Enable performance monitors.
    bool sdtrigOn_ = false;         // Enable debug triggers.
    bool activeTrig_ = false;       // True if any trigger should be evaluated.
    bool activeInstTrig_ = false;   // True if instruction triggers should be evaluated.
    bool enableGdb_ = false;        // Enable gdb mode.
    int gdbTcpPort_ = -1;           // Enable gdb mode.
    int gdbServerFd_ = -1;          // Listening socket for gdb TCP connections.
    bool newlib_ = false;           // Enable newlib system calls.
    bool linux_ = false;            // Enable linux system calls.
    bool amoInCacheableOnly_ = false;
    bool failOnInstLimit_ = false;

    uint32_t perfControl_ = ~0;     // Performance counter control (1 bit per counter)
    uint32_t prevPerfControl_ = ~0; // Value before current instruction.

    // Bit 2 (corresponds to MINSTRET in perfControl_) is 1 if MINSTRET is enabled
    // (not inhibited by MINSTRETCFG). Remaining bits are not used. This supports
    // the Smcntrpmf extension. This is updated whenver privilege mode changes.
    uint32_t minstretControl_ = 0x4; // Enabled by default.

    // Bit 0 is for MCYCLE what bit 2 is for MINSTRET. See minsretControl_.
    uint32_t mcycleControl_ = 0x1;   // Enabled by defalt.

    PrivilegeMode privMode_ = PrivilegeMode::Machine;   // Privilege mode.
    PrivilegeMode lastPriv_ = PrivilegeMode::Machine;   // Priv mode before current inst.

    URV ldStAddr_ = 0;              // Addr of data of most recent ld/st inst.
    unsigned zilsdAddrOffset_ = 0;  // RV32 Zilsd ld/sd: 4 while accessing the second word, else 0.
    uint64_t ldStPhysAddr1_ = 0;    // Physical address
    uint64_t ldStPhysAddr2_ = 0;    // Physical address of 2nd page across page boundary.
    unsigned ldStSize_ = 0;         // Non-zero if ld/st/atomic.
    uint64_t ldStData_ = 0;         // For tracing
    uint64_t ldStData2_ = 0;        // For amocas.q
    uint64_t ldStFaultAddr_ = 0;
    Pma ldStPma1_{};                // Pma of last ld/st, this is for cosim check.
    Pma ldStPma2_{};                // Pma of 2nd page of last ld/st if page crosser.
    bool ldStWrite_ = false;        // True if memory written by last store.
    bool ldStAtomic_ = false;       // True if amo or lr/sc
    bool scPassed_ = false;         // True if sc instruction is successful.

    bool virtMode_ = false;         // True if virtual (V) mode is on.
    bool lastVirt_ = false;         // Before current inst.
    bool hyperLs_ = false;          // True if last instr is hypervisor load/store.

    bool lastBreakpInterruptEnabled_ = false; // Before current inst
    bool logLabelEnabled_ = false;

    // These are used to get fast access to the FS and VS bits.
    Emstatus<URV> mstatus_;         // Cached value of mstatus CSR or mstatush/mstatus.
    MstatusFields<URV> vsstatus_;   // Cached value of vsstatus CSR
    HstatusFields<URV> hstatus_;    // Cached value of hstatus CSR
    URV effectiveMie_ = 0;          // Effective machine interrupt enable.
    URV effectiveSie_ = 0;          // Effective supervisor interrupt enable.
    URV effectiveVsie_ = 0;         // Effective v supervisor interrupt enable.
    HvictlFields hvictl_;           // Cached value of hvictl CSR

    bool cancelLrOnTrap_ = false;   // Cancel reservation on traps when true.
    bool cancelLrOnDebug_ = false;  // Cancel reservation on enter/exit debug mode.

    // Make hfence.gvma ignore huest physical addresses when true.
    bool hfenceGvmaIgnoresGpa_ = false;

    VirtMem::Mode lastPageMode_ = VirtMem::Mode::Bare;  // Before current inst
    VirtMem::Mode lastVsPageMode_ = VirtMem::Mode::Bare;
    VirtMem::Mode lastPageModeStage2_ = VirtMem::Mode::Bare;

    bool debugMode_ = false;         // True when in debug mode.
    bool dcsrStepIe_ = false;        // True if stepie bit set in dcsr.
    bool dcsrStep_ = false;          // True if step bit set in dcsr.

    // CSR values (indexed by CSR number) right after the last reset. A snapshot leaves out
    // the CSRs that are 0 and were 0 after reset, since loading a snapshot starts from reset.
    std::vector<URV> postResetCsrs_;
    bool ebreakInstDebug_ = false;   // True if debug mode entered from ebreak.
    URV debugParkLoop_ = ~URV(0);    // Jump to this address on entering debug mode.
    URV debugTrapAddr_ = ~URV(0);    // Jump to this address on exception in debug mode.
    URV debugParkLoopBytes_ = 64;    // Size of the debug park loop (program buffer).
    URV dmAddrStart_ = 0;            // Start of debug module address range.
    URV dmAddrEnd_ = 0;              // End of debug module address range.
    bool debugModeXretIllegal_ = false;
    bool enteredDebugMode_ = false;  // True if entered debug mode because of trigger or ebreak.
    bool lastDm_ = false;            // True if in debug-mode before current inst
    bool criticalError_ = false;     // In the critical-error state (Smdbltrp), until reset.
    bool criticalErrorStep_ = false; // The last step entered, or stayed in, the critical-error state.

    bool inDebugParkLoop_ = false;    // True if BREAKP exception goes to DPL.
    bool dmRelaxedPriv_ = false;      // True if debug module abstractcs.relaxed priv is set.

    bool clearMtvalOnIllInst_ = false;
    bool clearMtvalOnEbreak_ = false;
    bool clearMtvalOnEgs_ = false;
    bool egsConstraint_ = false;

    bool clearTinstOnCboInval_ = false;
    bool clearTinstOnCboFlush_ = false;
    bool clearTinstOnLrSc_ = false;
    bool clearTinstOnAmo_ = false;
    bool alignCboAddr_ = false;

    bool inSeqnMisaligned_ = false;     // Set if fully evaluate split misaligned accesses in-sequence.

    bool targetProgFinished_ = false;
    bool stepResult_ = false;        // Set by singleStep on caught exception (program success/fail).
    bool tracePtw_ = false;          // Trace paget table walk.
    bool mipPoked_ = false;          // Prevent MIP pokes from being clobbered by CLINT.
    bool seiPin_ = false;            // Supervisor external interrupt pin value.
    bool mtipEnabled_ = true;
    bool stipEnabled_ = true;
    unsigned mxlen_ = 8*sizeof(URV);
    util::file::SharedFile consoleOut_ = nullptr;

    int gdbInputFd_ = -1;  // Input file descriptor when running in gdb mode.

    InstProfiles instProfs_; // Instruction frequency manager

    std::vector<uint64_t> interruptStat_;  // Count of encoutred interrupts (indexed by cause).
    std::vector<uint64_t> exceptionStat_;  // Count of encoutered exceptions (indexed by cause).

    std::vector<InterruptCause> mInterrupts_;  // Possible M interrupts in high to low priority.
    std::vector<InterruptCause> sInterrupts_;  // Possible S interrupts in high to low priority.
    std::vector<InterruptCause> vsInterrupts_; // Possible VS interrupts in high to low priority.
    std::vector<uint64_t> nmInterrupts_;       // Possible NMIs in high to low priority.

    // Decoded instruction cache.
    std::vector<DecodedInst> decodeCache_;
    uint32_t decodeCacheSize_;
    uint32_t decodeCacheMask_;  // Derived from decodeCacheSize_

    // Following is for test-bench support. It allow us to cancel div/rem
    bool hasLastDiv_ = false;
    URV priorDivRdVal_ = 0;  // Prior value of most recent div/rem dest register.
    URV lastDivRd_ = 0;  // Target register of most recent div/rem instruction.

    uint64_t alarmInterval_ = 0; // Timer interrupt interval.
    uint64_t alarmLimit_ = ~uint64_t(0); // Timer interrupt when inst counter reaches this.
    uint64_t logStart_ = 0; // Start logging at this instruction rank.

    uint64_t wfiTimeout_ = 1;  // Non-zero: implementation-specified WFI time limit.
    bool wfiStallException_ = true;  // If false, an expired WFI stall does not trap.

    bool misalDataOk_ = true;
    bool misalHasPriority_ = true;
    bool misalOnCacheabilityCross_ = false;  // Misal exception on cacheable/non-cacheable page cross.
    bool misalOnNcLineCross_ = false;        // Misal exception on non-cacheable line cross.
    bool trapNonZeroVstart_ = true;  // Trap if vstart > 0 in arith vec instructions
    bool trapOobVstart_ = false;     // Trap if vstart out of bounds: vstart >= VLMAX
    bool logMaskedVecLoad_ = false;
    bool logMaskedVecStore_ = false;

    bool bigEnd_ = false;            // True if big endian
    bool stimecmpActive_ = false;    // True if STIMECMP CSR is implemented.
    bool vstimecmpActive_ = false;   // True if VSTIMECMP CSR is implemented.

    bool traceOn_ = true;
    uint64_t fetchPhysAddr2_ = 0;    // Physical address of the upper half of the last fetch.
    bool traceFileActive_ = false;   // An instruction-trace file is being written.
    uint64_t traceBegin_ = 0;
    uint64_t traceEnd_ = 0;
    uint64_t traceCount_ = 0;
    bool hasRoiRange_ = false;

    // Pointer masking modes.
    PmaskManager pmaskManager_;

    // Static tee (trusted execution environment).
    bool steeEnabled_ = false;
    TT_STEE::Stee stee_;
    bool steeInsec1_ = false;    // True if insecure access to a secure region.
    bool steeInsec2_ = false;    // True if insecure access to a secure region.
    bool steeTrapRead_ = false;  // Trap insecure read to secure device when true.

    // Exceptions injected by user.
    ExceptionCause injectException_ = ExceptionCause::NONE;
    uint64_t injectAddr_ = 0;
    bool injectExceptionIsLd_ = false;
    unsigned injectExceptionElemIx_ = 0;

    // Landing pad (zicfilp)
    bool mLpEnabled_ = false;
    bool sLpEnabled_ = false;
    bool vsLpEnabled_ = false;
    bool uLpEnabled_ = false;
    bool elp_ = false;

    // Shadow stack (zicfiss)
    URV ssp_ = 0;
    bool sSsEnabled_ = false;
    bool vsSsEnabled_ = false;
    bool uSsEnabled_ = false;
    bool shadowStackOn_ = false;

    VirtMem virtMem_;
    Isa isa_;
    bool csrMasksOverride_ = false;  // See setCsrConfigMasksOverrideDefault.
    Decoder decoder_;
    Disassembler disas_;
    std::shared_ptr<TT_IMSIC::Imsic> imsic_;
    uint64_t imsicMbase_ = 0;
    uint64_t imsicMend_ = 0;
    uint64_t imsicSbase_ = 0;
    uint64_t imsicSend_ = 0;
    std::function<bool(uint64_t, unsigned, uint64_t&)> imsicRead_ = nullptr;
    std::function<bool(uint64_t, unsigned, uint64_t)> imsicWrite_ = nullptr;
    std::shared_ptr<Pci> pci_;
    std::shared_ptr<TT_APLIC::Aplic> aplic_;
    std::shared_ptr<TT_ACLIC::Aclic> aclic_;
    std::shared_ptr<TT_IOMMU::Iommu> iommu_;

    // Callback invoked before a CSR instruction accesses a CSR.
    std::function<void(unsigned, CsrNumber)> preCsrInst_ = nullptr;

    // Callback invoked after a CSR instruction accesses a CSR or, in
    // the case of an exception, after the CSR instruction takes the
    // exception.
    std::function<void(unsigned, CsrNumber)> postCsrInst_ = nullptr;

    // Callback invoked before execution of an instruction. Callback
    // invoked as follows: preInst_(hart, halt, reset), and upon completion
    // the hart will halt if halt is true and will reset if reset is true.
    // If both halt and reset are true, reset takes precedence.
    std::function<void(Hart<URV>&, bool&, bool&)> preInst_ = nullptr;

    // Basic-block stats.
    struct BbStat
    {
      uint64_t count_ = 0;      // Number of times basic block is entered.
      uint64_t access_ = 0;     // Data cache accesses on 1st entry to block.
      uint64_t hit_ = 0;        // Data cache hits on 1st entry to block.
    };
    uint64_t bbInsts_ = 0;              // Count of basic-block instructions.
    uint64_t bbLimit_ = ~uint64_t(0);   // Threshold at which we dump data.
    uint64_t bbPc_ = 0;                 // Entry PC of current basic block.
    uint64_t bbCacheAccess_ = 0;
    uint64_t bbCacheHit_ = 0;
    bool bbPrevIsBranch_ = true;        // Next instruction starts a basic block.

    std::unordered_map<uint64_t, BbStat> basicBlocks_; // Map pc to basic-block frequency.
    util::file::SharedFile bbFile_;

    std::shared_ptr<TT_CACHE::Cache> fetchCache_;
    std::shared_ptr<TT_CACHE::Cache> dataCache_;

    struct McmOpcode
    {
      uint64_t tag_ = 0;
      uint64_t addr_ = 0;
      unsigned size_ = 0;
      unsigned opcode_ = 0;
      uint64_t addr2_ = 0;
      unsigned size2_ = 0;
      unsigned opcode2_ = 0;
    };

    // Map an instruction tag to opcode.
    std::unordered_map<uint64_t, McmOpcode> mcmOpcodes_;

    std::string branchTraceFile_;       // Branch trace file.
    struct BranchRecord
    {
      BranchRecord(char type = 0, uint64_t pc = 0, uint64_t nextPc = 0, uint8_t size = 0)
	: pc_(pc), nextPc_(nextPc), type_(type), size_(size)
      { }

      uint64_t pc_ = 0;
      uint64_t nextPc_ = 0;
      char type_ = 0;
      uint8_t size_ = 0;
    };
    boost::circular_buffer<BranchRecord> branchBuffer_;

    // Record of combined I and D cache line-aligned accesses. This includes CMOs and fence.i.
    // This only has explicit addresses (not implicit like ptw). We collapse consecutive I-side
    // and D-side accesses separately.
    std::string cacheTraceFile_;
    struct CacheRecord
    {
      char type_ = 0;             // R/W/X/E (fence.i)/V (inval).
      uint64_t vlineNum_ = 0;     // Cache line address.
      uint64_t plineNum_ = 0;
      uint64_t count_ = 0;        // Last total instr associated with this access (instCounter_).
    };
    boost::circular_buffer<CacheRecord> cacheBuffer_;
    uint64_t cachePushCount_ = 0;   // Records ever pushed into cacheBuffer_.

    // Push numbers (1-based, see cachePushCount_) of the last fetch and data
    // records, 0 if none. Pointers into the circular buffer would silently
    // refer to a newer record once theirs is overwritten.
    uint64_t lastCacheFetch_ = 0;
    uint64_t lastCacheData_ = 0;

    /// Append a record to the cache trace.
    void pushCacheRecord(const CacheRecord& rec)
    {
      cacheBuffer_.push_back(rec);
      ++cachePushCount_;
    }

    /// Return the cache trace record with the given push number, or nullptr
    /// if there is none or it has been overwritten.
    CacheRecord* cacheRecord(uint64_t pushNum)
    {
      uint64_t age = cachePushCount_ - pushNum + 1;  // 1 for the newest record
      if (pushNum == 0 or age > cacheBuffer_.size())
        return nullptr;
      return &cacheBuffer_[cacheBuffer_.size() - age];
    }

    std::shared_ptr<Mcm<URV>> mcm_;    // Memory consistency model.
    std::shared_ptr<PerfApi> perfApi_; // Memory consistency model.
    bool ooo_ = false;                 // Out of order execution (mcm or perfApi).

    bool wrsCancelsLr_ = true;         // wrs_sto/wrs_nto instructions do cancel-lr.

    util::file::SharedFile initStateFile_;
    std::unordered_set<uint64_t> initInstrLines_;
    std::unordered_set<uint64_t> initDataLines_;

    bool traceHeaderPrinted_ = false;
    bool ownTrace_ = false;

    bool semihostOn_ = false;          // True is semi-hosting enabled.
    // PCs of slli in active semi-hosting sequences (which may be nested if an instruction
    // in one sequence is trapped and the trap handler has its own semi-hosting sequence).
    std::vector<uint64_t> semihostPcs_;

    bool hintOps_ = false; // Enable HINT ops.
    bool canReceiveInterrupts_ = false;  // True if interruptable without AIA/ACLINT
    bool pointerMaskOn_ = false;         // True if pointer masking enabled.
    bool coherentIcache_ = false;        // True if instruction cache is coherent.

    bool traceCacheOn_ = false;          // Generate a trace of cache line accesses when true.
    bool addrTrigsReportEa_ = false;
    unsigned unreadableInstTrigSize_ = 4;  // See configTriggerUnreadableInstSize.
    bool bbl_ = false;                   // Temporary: Enable Babylon PMA spec.

    bool noPtesInIo_ = false;            // If true fault on translation process
                                         // accessing PTEs in IO regions.
    bool noPtesInNc_ = false;            // If true fault on translation process
                                         // accessing PTEs in NC regions.

    // For lockless handling of MIP. We assume the software won't
    // trigger multiple interrupts while handling. To be cleared when
    // hart marks relevant bit in MIP.
    union InterruptAlarm
    {
      struct
      {
        bool flag_ : 1;
        bool alarm_ : 1;
      } bits_;

      uint8_t value_ = 0;
    };
    InterruptAlarm swInterrupt_;
  };
}

