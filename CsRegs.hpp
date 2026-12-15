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

#include <array>
#include <cstdint>
#include <utility>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <functional>
#include <cassert>
#include "Triggers.hpp"
#include "PerfRegs.hpp"
#include "CsrFields.hpp"
#include "PmpManager.hpp"
#include "PmaManager.hpp"
#include "imsic/Imsic.hpp"
#include "Aclic.hpp"
#include "util.hpp"


namespace WdRiscv
{

  class Isa;


  /// Control and status register number.
  enum class CsrNumber : uint32_t
    {
      // Machine mode registers.

      // Machine info.
      MVENDORID = 0xF11,
      MARCHID = 0xF12,
      MIMPID = 0xF13,
      MHARTID = 0xF14,
      MCONFIGPTR = 0xF15,

      // Machine trap setup.
      MSTATUS = 0x300,
      MISA = 0x301,
      MEDELEG = 0x302,
      MIDELEG = 0x303,
      MIE = 0x304,
      MTVEC = 0x305,
      MCOUNTEREN = 0x306,
      MSTATUSH = 0x310,
      MCOUNTINHIBIT = 0x320,

      // Machine trap handling
      MSCRATCH = 0x340,
      MEPC = 0x341,
      MCAUSE = 0x342,
      MTVAL = 0x343,
      MIP = 0x344,
      MTINST = 0x34A,
      MTVAL2 = 0x34B,
      MCTRCTL = 0x34E,      // Machine control transfer records control (Smctr)

      // Machine protection and translation.
      PMPCFG0 = 0x3a0,
      PMPCFG1 = 0x3a1,
      PMPCFG2 = 0x3a2,
      PMPCFG3 = 0x3a3,
      PMPCFG4 = 0x3a4,
      PMPCFG5 = 0x3a5,
      PMPCFG6 = 0x3a6,
      PMPCFG7 = 0x3a7,
      PMPCFG8 = 0x3a8,
      PMPCFG9 = 0x3a9,
      PMPCFG10 = 0x3aa,
      PMPCFG11 = 0x3ab,
      PMPCFG12 = 0x3ac,
      PMPCFG13 = 0x3ad,
      PMPCFG14 = 0x3ae,
      PMPCFG15 = 0x3af,
      PMPADDR0 = 0x3b0,
      PMPADDR63 = 0x3ef,
      MCYCLECFG = 0x321,
      MINSTRETCFG = 0x322,
      MCYCLECFGH = 0x721,
      MINSTRETCFGH = 0x722,

      // Machine configuration.
      MENVCFG = 0x30a,
      MENVCFGH = 0x31a,
      MSECCFG = 0x747,
      MSECCFGH = 0x757,

      // Non maskable interrupts
      MNSCRATCH = 0x740,
      MNEPC = 0x741,
      MNCAUSE = 0x742,
      MNSTATUS = 0x744,

      // Machine Counter/Timers
      MCYCLE = 0xb00,
      MINSTRET = 0xb02,
      MHPMCOUNTER3 = 0xb03,
      MHPMCOUNTER4 = 0xb04,
      MHPMCOUNTER5 = 0xb05,
      MHPMCOUNTER6 = 0xb06,
      MHPMCOUNTER7 = 0xb07,
      MHPMCOUNTER8 = 0xb08,
      MHPMCOUNTER9 = 0xb09,
      MHPMCOUNTER10 = 0xb0a,
      MHPMCOUNTER11 = 0xb0b,
      MHPMCOUNTER12 = 0xb0c,
      MHPMCOUNTER13 = 0xb0d,
      MHPMCOUNTER14 = 0xb0e,
      MHPMCOUNTER15 = 0xb0f,
      MHPMCOUNTER16 = 0xb10,
      MHPMCOUNTER17 = 0xb11,
      MHPMCOUNTER18 = 0xb12,
      MHPMCOUNTER19 = 0xb13,
      MHPMCOUNTER20 = 0xb14,
      MHPMCOUNTER21 = 0xb15,
      MHPMCOUNTER22 = 0xb16,
      MHPMCOUNTER23 = 0xb17,
      MHPMCOUNTER24 = 0xb18,
      MHPMCOUNTER25 = 0xb19,
      MHPMCOUNTER26 = 0xb1a,
      MHPMCOUNTER27 = 0xb1b,
      MHPMCOUNTER28 = 0xb1c,
      MHPMCOUNTER29 = 0xb1d,
      MHPMCOUNTER30 = 0xb1e,
      MHPMCOUNTER31 = 0xb1f,

      MCYCLEH = 0xb80,
      MINSTRETH = 0xb82,
      MHPMCOUNTER3H = 0xb83,
      MHPMCOUNTER4H = 0xb84,
      MHPMCOUNTER5H = 0xb85,
      MHPMCOUNTER6H = 0xb86,
      MHPMCOUNTER7H = 0xb87,
      MHPMCOUNTER8H = 0xb88,
      MHPMCOUNTER9H = 0xb89,
      MHPMCOUNTER10H = 0xb8a,
      MHPMCOUNTER11H = 0xb8b,
      MHPMCOUNTER12H = 0xb8c,
      MHPMCOUNTER13H = 0xb8d,
      MHPMCOUNTER14H = 0xb8e,
      MHPMCOUNTER15H = 0xb8f,
      MHPMCOUNTER16H = 0xb90,
      MHPMCOUNTER17H = 0xb91,
      MHPMCOUNTER18H = 0xb92,
      MHPMCOUNTER19H = 0xb93,
      MHPMCOUNTER20H = 0xb94,
      MHPMCOUNTER21H = 0xb95,
      MHPMCOUNTER22H = 0xb96,
      MHPMCOUNTER23H = 0xb97,
      MHPMCOUNTER24H = 0xb98,
      MHPMCOUNTER25H = 0xb99,
      MHPMCOUNTER26H = 0xb9a,
      MHPMCOUNTER27H = 0xb9b,
      MHPMCOUNTER28H = 0xb9c,
      MHPMCOUNTER29H = 0xb9d,
      MHPMCOUNTER30H = 0xb9e,
      MHPMCOUNTER31H = 0xb9f,

      // Machine counter setup.
      MHPMEVENT3 = 0x323,
      MHPMEVENT4 = 0x324,
      MHPMEVENT5 = 0x325,
      MHPMEVENT6 = 0x326,
      MHPMEVENT7 = 0x327,
      MHPMEVENT8 = 0x328,
      MHPMEVENT9 = 0x329,
      MHPMEVENT10 = 0x32a,
      MHPMEVENT11 = 0x32b,
      MHPMEVENT12 = 0x32c,
      MHPMEVENT13 = 0x32d,
      MHPMEVENT14 = 0x32e,
      MHPMEVENT15 = 0x32f,
      MHPMEVENT16 = 0x330,
      MHPMEVENT17 = 0x331,
      MHPMEVENT18 = 0x332,
      MHPMEVENT19 = 0x333,
      MHPMEVENT20 = 0x334,
      MHPMEVENT21 = 0x335,
      MHPMEVENT22 = 0x336,
      MHPMEVENT23 = 0x337,
      MHPMEVENT24 = 0x338,
      MHPMEVENT25 = 0x339,
      MHPMEVENT26 = 0x33a,
      MHPMEVENT27 = 0x33b,
      MHPMEVENT28 = 0x33c,
      MHPMEVENT29 = 0x33d,
      MHPMEVENT30 = 0x33e,
      MHPMEVENT31 = 0x33f,

      MHPMEVENT3H = 0x723,
      MHPMEVENT4H = 0x724,
      MHPMEVENT5H = 0x725,
      MHPMEVENT6H = 0x726,
      MHPMEVENT7H = 0x727,
      MHPMEVENT8H = 0x728,
      MHPMEVENT9H = 0x729,
      MHPMEVENT10H = 0x72a,
      MHPMEVENT11H = 0x72b,
      MHPMEVENT12H = 0x72c,
      MHPMEVENT13H = 0x72d,
      MHPMEVENT14H = 0x72e,
      MHPMEVENT15H = 0x72f,
      MHPMEVENT16H = 0x730,
      MHPMEVENT17H = 0x731,
      MHPMEVENT18H = 0x732,
      MHPMEVENT19H = 0x733,
      MHPMEVENT20H = 0x734,
      MHPMEVENT21H = 0x735,
      MHPMEVENT22H = 0x736,
      MHPMEVENT23H = 0x737,
      MHPMEVENT24H = 0x738,
      MHPMEVENT25H = 0x739,
      MHPMEVENT26H = 0x73a,
      MHPMEVENT27H = 0x73b,
      MHPMEVENT28H = 0x73c,
      MHPMEVENT29H = 0x73d,
      MHPMEVENT30H = 0x73e,
      MHPMEVENT31H = 0x73f,

      // Supervisor mode registers.

      // Supervisor trap setup.
      SSTATUS = 0x100,
      SIE = 0x104,
      STVEC = 0x105,
      SCOUNTEREN = 0x106,
      SCOUNTINHIBIT = 0x120,

      SENVCFG = 0x10a,
      SCOUNTOVF = 0xda0,

      // Supervisor Trap Handling 
      SSCRATCH = 0x140,
      SEPC = 0x141,
      SCAUSE = 0x142,
      STVAL = 0x143,
      SIP = 0x144,
      STIMECMP = 0x14d,
      STIMECMPH = 0x15d,
      SCTRCTL = 0x14E,      // Supervisor control transfer records control (Smctr/Ssctr)
      SCTRSTATUS = 0x14F,   // Supervisor control transfer records status (Smctr/Ssctr)
      SCTRDEPTH = 0x15F,    // Supervisor control transfer records depth (Smctr/Ssctr)
      // Supervisor Protection and Translation
      SATP = 0x180,

      // Quality of service
      SRMCFG = 0x181,

      // Hypervisor registers
      HSTATUS = 0x600,
      HEDELEG = 0x602,
      HIDELEG = 0x603,
      HIE = 0x604,
      HCOUNTEREN = 0x606,
      HGEIE = 0x607,
      HTVAL = 0x643,
      HIP = 0x644,
      HVIP = 0x645,
      HTINST = 0x64A,
      HGEIP = 0xE12,
      HENVCFG = 0x60A,
      HENVCFGH = 0x61A,
      HGATP = 0x680,
      HCONTEXT = 0x6A8,
      HTIMEDELTA = 0x605,
      HTIMEDELTAH = 0x615,

      // Virtual supervisor
      VSSTATUS = 0x200,
      VSIE = 0x204,
      VSTVEC = 0x205,
      VSSCRATCH = 0x240,
      VSEPC = 0x241,
      VSCAUSE = 0x242,
      VSTVAL = 0x243,
      VSIP = 0x244,
      VSTIMECMP = 0x24d,
      VSTIMECMPH = 0x25d,
      VSCTRCTL = 0x24E,     // Virtual supervisor control transfer records control ((Smctr/Ssctr)+H)
      VSATP = 0x280,

      // User mode registers.

      // User Floating-Point CSRs
      FFLAGS = 0x001,    // Not modeled directly. Part of FCSR.
      FRM = 0x002,       // Not modeled directly. Part of FCSR.
      FCSR = 0x003,

      // User Counter/Timers
      CYCLE = 0xc00,
      TIME = 0xc01,
      INSTRET = 0xc02,
      HPMCOUNTER3 = 0xc03,
      HPMCOUNTER4 = 0xc04,
      HPMCOUNTER5 = 0xc05,
      HPMCOUNTER6 = 0xc06,
      HPMCOUNTER7 = 0xc07,
      HPMCOUNTER8 = 0xc08,
      HPMCOUNTER9 = 0xc09,
      HPMCOUNTER10 = 0xc0a,
      HPMCOUNTER11 = 0xc0b,
      HPMCOUNTER12 = 0xc0c,
      HPMCOUNTER13 = 0xc0d,
      HPMCOUNTER14 = 0xc0e,
      HPMCOUNTER15 = 0xc0f,
      HPMCOUNTER16 = 0xc10,
      HPMCOUNTER17 = 0xc11,
      HPMCOUNTER18 = 0xc12,
      HPMCOUNTER19 = 0xc13,
      HPMCOUNTER20 = 0xc14,
      HPMCOUNTER21 = 0xc15,
      HPMCOUNTER22 = 0xc16,
      HPMCOUNTER23 = 0xc17,
      HPMCOUNTER24 = 0xc18,
      HPMCOUNTER25 = 0xc19,
      HPMCOUNTER26 = 0xc1a,
      HPMCOUNTER27 = 0xc1b,
      HPMCOUNTER28 = 0xc1c,
      HPMCOUNTER29 = 0xc1d,
      HPMCOUNTER30 = 0xc1e,
      HPMCOUNTER31 = 0xc1f,

      MTYPE = 0xc23,   // Matrix type.

      CYCLEH = 0xc80,
      TIMEH = 0xc81,
      INSTRETH = 0xc82,
      HPMCOUNTER3H = 0xc83,
      HPMCOUNTER4H = 0xc84,
      HPMCOUNTER5H = 0xc85,
      HPMCOUNTER6H = 0xc86,
      HPMCOUNTER7H = 0xc87,
      HPMCOUNTER8H = 0xc88,
      HPMCOUNTER9H = 0xc89,
      HPMCOUNTER10H = 0xc8a,
      HPMCOUNTER11H = 0xc8b,
      HPMCOUNTER12H = 0xc8c,
      HPMCOUNTER13H = 0xc8d,
      HPMCOUNTER14H = 0xc8e,
      HPMCOUNTER15H = 0xc8f,
      HPMCOUNTER16H = 0xc90,
      HPMCOUNTER17H = 0xc91,
      HPMCOUNTER18H = 0xc92,
      HPMCOUNTER19H = 0xc93,
      HPMCOUNTER20H = 0xc94,
      HPMCOUNTER21H = 0xc95,
      HPMCOUNTER22H = 0xc96,
      HPMCOUNTER23H = 0xc97,
      HPMCOUNTER24H = 0xc98,
      HPMCOUNTER25H = 0xc99,
      HPMCOUNTER26H = 0xc9a,
      HPMCOUNTER27H = 0xc9b,
      HPMCOUNTER28H = 0xc9c,
      HPMCOUNTER29H = 0xc9d,
      HPMCOUNTER30H = 0xc9e,
      HPMCOUNTER31H = 0xc9f,

      // Debug/Trace registers.
      SCONTEXT  = 0x5a8,
      TSELECT   = 0x7a0,
      TDATA1    = 0x7a1,
      TDATA2    = 0x7a2,
      TDATA3    = 0x7a3,
      TINFO     = 0x7a4,
      TCONTROL  = 0x7a5,
      MCONTEXT  = 0x7a8,
      MSCONTEXT = 0x7aa,

      // Debug mode registers.
      _MIN_DBG  = 0x7b0,
      DCSR      = 0x7b0,
      DPC       = 0x7b1,
      DSCRATCH0 = 0x7b2,
      DSCRATCH1 = 0x7b3,
      _MAX_DBG  = 0x7bf,

      // Vector extension register.
      VSTART   = 0x008,
      VXSAT    = 0x009,
      VXRM     = 0x00a,
      VCSR     = 0x00f,
      VL       = 0xc20,
      VTYPE    = 0xc21,
      VLENB    = 0xc22,

      SSPCS    = 0x149,      // Supervisor conditional stack pointer (Sscsps)
      MSPCS    = 0x349,      // Machine conditional stack pointer (Smcsps)

      SISTATUS  = 0x146,     // Supervisor interrupt status (Ssnip)
      MISTATUS  = 0x346,     // Machine interrupt status (Smnip)
      SITHRESHOLD = 0x147,   // Supervisor interrupt enable threshold
      MITHRESHOLD = 0x347,   // Machine interrupt enable threshold
      STOPSI     = 0x148,    // Supervisor top signed interrupt (Smidctrl)
      MTOPSI     = 0x348,    // Machine top signed interrupt (Smidctrl)

      MIJT       = 0x307,    // ACLIC extension Smijt (M-mode jump table base)
      SIJT       = 0x107,    // ACLIC extension Ssijt (S-mode jump table base)

      // Advanced interrupt architecture (AIA)
      MISELECT   = 0x350,
      MIREG      = 0x351,
      MIREG2     = 0x352,
      MIREG3     = 0x353,
      MIREG4     = 0x355,
      MIREG5     = 0x356,
      MIREG6     = 0x357,
      MTOPEI     = 0x35c,
      MTOPI      = 0xFB0,
      MVIEN      = 0x308,
      MVIP       = 0x309,
      MEDELEGH   = 0x312,
      MIDELEGH   = 0x313,
      MIEH       = 0x314,
      MVIENH     = 0x318,
      MVIPH      = 0x319,
      MIPH       = 0x354,
      SISELECT   = 0x150,
      SIREG      = 0x151,
      SIREG2     = 0x152,
      SIREG3     = 0x153,
      SIREG4     = 0x155,
      SIREG5     = 0x156,
      SIREG6     = 0x157,
      STOPEI     = 0x15c,
      STOPI      = 0xdb0,
      SIEH       = 0x114,
      SIPH       = 0x154,
      HVIEN      = 0x608,
      HVICTL     = 0x609,
      HVIPRIO1   = 0x646,
      HVIPRIO2   = 0x647,
      VSISELECT  = 0x250,
      VSIREG     = 0x251,
      VSIREG2    = 0x252,
      VSIREG3    = 0x253,
      VSIREG4    = 0x255,
      VSIREG5    = 0x256,
      VSIREG6    = 0x257,
      VSTOPEI    = 0x25c,
      VSTOPI     = 0xeb0,
      HEDELEGH   = 0x612,
      HIDELEGH   = 0x613,
      HVIENH     = 0x618,
      HVIPH      = 0x655,
      HVIPRIO1H  = 0x656,
      HVIPRIO2H  = 0x657,
      VSIEH      = 0x214,
      VSIPH      = 0x254,

      // Stateen CSR
      SSTATEEN0   = 0x10c,
      SSTATEEN1   = 0x10d,
      SSTATEEN2   = 0x10e,
      SSTATEEN3   = 0x10f,
      MSTATEEN0   = 0x30c,
      MSTATEEN1   = 0x30d,
      MSTATEEN2   = 0x30e,
      MSTATEEN3   = 0x30f,
      MSTATEEN0H  = 0x31c,
      MSTATEEN1H  = 0x31d,
      MSTATEEN2H  = 0x31e,
      MSTATEEN3H  = 0x31f,
      HSTATEEN0   = 0x60c,
      HSTATEEN1   = 0x60d,
      HSTATEEN2   = 0x60e,
      HSTATEEN3   = 0x60f,
      HSTATEEN0H  = 0x61c,
      HSTATEEN1H  = 0x61d,
      HSTATEEN2H  = 0x61e,
      HSTATEEN3H  = 0x61f,

      // Entropy source
      SEED        = 0x015,

      // Shadow stack
      SSP         = 0x011,

      // Tenstorrent Ascalon CSRs
      PMACFG0   = 0x7e0,   // Physical memory protection
      PMACFG15  = 0x7ef,
      PMAMASK0  = 0x7f0,
      PMAMASK15 = 0x7ff,
      C_MATP    = 0x7c7,   // Machine address translation and protection

      MAX_CSR_ = 0xfff,
      MIN_CSR_ = 0      // csr with smallest number
    };


  /// Return true if first csr number is smaller than the second.
  inline bool operator< (CsrNumber a, CsrNumber b)
  { return static_cast<unsigned>(a) < static_cast<unsigned>(b); }

  /// Return true if first csr number is smaller than or equal the second.
  inline bool operator<= (CsrNumber a, CsrNumber b)
  { return static_cast<unsigned>(a) <= static_cast<unsigned>(b); }

  /// Return true if first csr number is greater than the second.
  inline bool operator> (CsrNumber a, CsrNumber b)
  { return static_cast<unsigned>(a) > static_cast<unsigned>(b); }

  /// Return true if first csr number is greater than or equal the second.
  inline bool operator>= (CsrNumber a, CsrNumber b)
  { return static_cast<unsigned>(a) >= static_cast<unsigned>(b); }


  /// True if csr is mireg / mireg2 / ... / mireg6.
  inline bool
  isMiregCsr(CsrNumber n)
  {
    using CN = CsrNumber;
    return n == CN::MIREG or n == CN::MIREG2 or n == CN::MIREG3 or
           n == CN::MIREG4 or n == CN::MIREG5 or n == CN::MIREG6;
  }

  /// True if csr is sireg / sireg2 / ... / sireg6.
  inline bool
  isSiregCsr(CsrNumber n)
  {
    using CN = CsrNumber;
    return n == CN::SIREG or n == CN::SIREG2 or n == CN::SIREG3 or
           n == CN::SIREG4 or n == CN::SIREG5 or n == CN::SIREG6;
  }

  /// True if csr is vsireg / vsireg2 / ... / vsireg6.
  inline bool
  isVsiregCsr(CsrNumber n)
  {
    using CN = CsrNumber;
    return n == CN::VSIREG or n == CN::VSIREG2 or n == CN::VSIREG3 or
           n == CN::VSIREG4 or n == CN::VSIREG5 or n == CN::VSIREG6;
  }

  /// True if csr is an *ireg* window (mireg*, sireg*, or vsireg*).
  inline bool
  isIregCsr(CsrNumber n)
  { return isMiregCsr(n) or isSiregCsr(n) or isVsiregCsr(n); }


  template <typename URV>
  class CsRegs;

  /// Model a control and status register. The template type URV
  /// (unsigned register value) is the type of the register value. It
  /// must be uint32_t for 32-bit implementations and uint64_t for
  /// 64-bit.
  template <typename URV>
  class Csr
  {
  public:

    /// Default constructor.
    Csr() : valuePtr_(&value_)
    { }

    /// Constructor. The mask indicates which bits are writable: A zero bit
    /// in the mask corresponds to a non-writable (preserved) bit in the
    /// register value. To make the whole register writable, set mask to
    /// all ones.
    Csr(std::string name, CsrNumber number, bool mandatory,
	bool implemented, URV value, URV writeMask = ~URV(0))
      : name_(std::move(name)), number_(number), mandatory_(mandatory),
	implemented_(implemented), initialValue_(value),
        privMode_(PrivilegeMode((unsigned(number) & 0x300) >> 8)), value_(value),
	valuePtr_(&value_), writeMask_(writeMask), pokeMask_(writeMask)
    {
    }

    /// Copy constructor is not available.
    Csr(const Csr<URV>& other) = delete;

    void operator=(const Csr<URV>& other) = delete;

    /// Return lowest privilege mode that can access the register.
    /// Bits 9 and 8 of the register number encode the privilege mode.
    /// Privilege of user level performance counter is modified by
    /// mcounteren.
    PrivilegeMode privilegeMode() const
    { return privMode_; }

    /// Return true if register is read-only. Bits ten and eleven of
    /// the register number denote read-only when both one and read-write
    /// otherwise.
    bool isReadOnly() const
    { return (unsigned(number_) & 0xc00) == 0xc00 or number_ == CsrNumber::HGEIP; }

    /// Return true if register is implemented.
    bool isImplemented() const
    { return implemented_ and not userDisabled_; }

    /// Return true if an illegal instruction exception should be raised when this
    /// register is accessed in virtual mode (VS/VU). This applies to custom CSRs only and
    /// should not be invoked for non-custom CSRs.
    bool illegalTrapInVirtualMode() const
    { return illTrapInVirt_; }

    /// Return true if a virtual instruction exception should be raised when this register
    /// is accessed in virtual mode (VS/VU). This applies to custom CSRs only and should
    /// not be invoked for non-custom CSRs.
    bool virtualTrapInVirtualMode() const
    { return virtTrapInVirt_; }

    /// Mark register as causing an trap( illegal instruction when illegal is true and
    /// virtual instruction otherwise) when accessed in virtual mode (VS/VU). This applies
    /// to custom CSRs only and should not be invoked for non-custom CSRs.
    void setTrapInVirtualMode(bool flag, bool illegal)
    {
      if (not flag)
        {
          illTrapInVirt_ = false;
          virtTrapInVirt_ = false;
        }
      else
        {
          illTrapInVirt_ = illegal;
          virtTrapInVirt_ = not illegal;
        }
    }

    /// Mark register as explicitly enabled ("exists": true) by user configuration.
    void setUserEnabled(bool flag)
    { userEnabled_ = flag; }

    /// Return true if register is mandatory (not optional).
    bool isMandatory() const
    { return mandatory_; }

    /// Return true if this is a hypervisor register.
    bool isHypervisor() const
    { return hyper_; }

    /// Return true if this is a supervisor register that maps to a
    /// virtual supervisor register (e.g. sstatus maps to vsstatus).
    bool mapsToVirtual() const
    { return mapsToVirtual_; }

    /// Return true if this is a high-half of anther CSR (e.g. MSTATUSH is
    /// the high half of MSTATUS). Relevant in RV32.
    bool isHighHalf() const
    { return isHigh_; }

    /// Return true if this is a low-half of anther CSR (e.g. MSTATUSH is the high half of
    /// MSTATUS). Relevant in RV32.
    bool isLowHalf() const
    { return isLow_; }

    /// Mark this CSR as the high-half of another CSR (e.g. MSTATUSH is the high half
    /// of MSTATUS). Relevant in RV32.
    void markAsHighHalf(CsrNumber low)
    { isHigh_ = true; peer_ = low; }

    /// Mark this CSR as the low half the given other CSR (e.g. MSTATUS is the low half of
    /// MSTATUS).  Relevant in RV32.
    void markAsLowHalf(CsrNumber high)
    { isLow_ = true;  peer_ = high; }

    /// Return true if this CSR is the high half of a pair of CSRs and set low to the
    /// number of the low CSR. Return false otherwise, leaving low unmodified.
    bool getLowHalf(CsrNumber& low) const
    {
      if (isHigh_)
        low = peer_;
      return isHigh_;
    }

    /// Return true if this CSR is the low half of a pair of CSRs and set high to the
    /// number of the high CSR. Return false otherwise, leaving high unmodified.
    bool getHighHalf(CsrNumber& high) const
    {
      if (isLow_)
        high = peer_;
      return isLow_;
    }

    /// Mark this CSR as belonhing to the AIA extension.
    void markAia(bool flag)
    { aia_ = flag; }

    /// Return true if this an AIA CSR.
    bool isAia() const
    { return aia_; }

    /// Return true if this register has been marked as a debug-mode
    /// register.
    bool isDebug() const
    { return debug_; }

    /// Return the current value of this register masked by the read mask.  The read mask
    /// is used to reflect the effective value of fields that are currently read-only-zero
    /// but may become readable/writable later in the run.
    URV read() const
    { return *valuePtr_ & readMask_; }

    /// Return the current value of the register. This is not affected by the read mask.
    URV value() const
    { return *valuePtr_; }

    /// Return the write-mask associated with this register. A
    /// register value bit is writable by the write method if and only
    /// if the corresponding bit in the mask is 1; otherwise, the bit
    /// is preserved.
    URV getWriteMask() const
    { return writeMask_; }

    /// Return the poke mask associated with this register. A register
    /// value bit is modifiable if and only if the corresponding bit
    /// in the mask is 1; otherwise, the bit is preserved. The write
    /// mask is used by the CSR write instructions. The poke mask
    /// allows the caller to change bits that are read only for CSR
    /// instructions but are modifiable by the hardware.
    URV getPokeMask() const
    { return pokeMask_; }

    URV getReadMask() const
    { return readMask_; }

    /// Return the reset value of this CSR.
    URV getResetValue() const
    { return initialValue_; }

    /// Return the number of this register.
    CsrNumber getNumber() const
    { return number_; }

    /// Return the name of this register.
    std::string_view getName() const
    { return name_; }

    /// Register a pre-poke call back which will get invoked with CSR and
    /// poked value.
    void registerPrePoke(std::function<void(Csr<URV>&, URV&)> func)
    { prePoke_.push_back(func); }

    /// Register a pre-write call back which will get invoked with
    /// CSR and written value.
    void registerPreWrite(std::function<void(Csr<URV>&, URV&)> func)
    { preWrite_.push_back(func); }

    /// Register a post-poke call back which will get invoked with CSR and
    /// poked value.
    void registerPostPoke(std::function<void(Csr<URV>&, URV)> func)
    { postPoke_.push_back(func); }

    /// Register a post-write call back which will get invoked with
    /// CSR and written value.
    void registerPostWrite(std::function<void(Csr<URV>&, URV)> func)
    { postWrite_.push_back(func); }

    /// Register a post-reset call back.
    void registerPostReset(std::function<void(Csr<URV>&)> func)
    { postReset_.push_back(func); }

    /// Change the write mask of this CSR. Bits set in the mask will be writable by CSR
    /// instructions assuming they are implemented (corresponding poke mask bits are also
    /// set). Bits cleared in the mask will not be writable.
    void setWriteMask(URV mask)
    { writeMask_ = mask; }

    /// Get field width of CSR
    unsigned width(std::string_view field) const
    {
      for (auto& f : fields_)
        {
          if (f.field == field)
            return f.width;
        }
    }

    struct Field
    {
      std::string field{};
      unsigned width = 0U;
    };

    // Returns CSR fields
    const std::vector<Field>& fields() const
    { return fields_; }

    /// Define the privilege mode of this CSR.
    void definePrivilegeMode(PrivilegeMode mode)
    { privMode_ = mode; }

    /// Mark this CSR as mapping to the given CSR when accessed in virtual mode (V=1).
    /// This is used for custom CSRs whose virtual counterpart is defined in the
    /// configuration file.
    void setVirtualCounterpart(CsrNumber target)
    {
      mapsToVirtual_ = true;
      virtNum_ = target;
    }

    /// Return the number of the CSR to which this CSR maps in virtual mode. Only
    /// meaningful if mapsToVirtual() is true.
    CsrNumber virtualCounterpart() const
    { return virtNum_; }

  protected:

    friend class CsRegs<URV>;
    friend class Hart<URV>;

    /// Associate given location with the value of this CSR. The
    /// previous value of the CSR is lost. If given location is null
    /// then the default location defined in this object is restored.
    void tie(URV* location)
    { valuePtr_ = location ? location : &value_; }

    /// Reset to initial (power-on) value.
    void reset()
    {
      *valuePtr_ = initialValue_;
      for (auto func : postReset_)
        func(*this);
    }

    /// Change the privilege required to access the register. This is
    /// used to control access to the user-level performance counters.
    void setPrivilegeMode(PrivilegeMode mode)
    { privMode_ = mode; }

    /// Configure.
    void config(std::string name, CsrNumber num, bool mandatory,
		bool implemented, URV value, URV writeMask, URV pokeMask)
    {
      name_ = std::move(name);
      number_ = num;
      mandatory_ = mandatory;
      implemented_ = implemented;
      initialValue_ = value;
      writeMask_ = writeMask;
      pokeMask_ = pokeMask;
      *valuePtr_ = value;
    }

    /// Define the mask used by the poke method to write this
    /// register. The mask defined the register bits that are
    /// modifiable (even though such bits may not be writable using a
    /// CSR instruction). For example, the meip bit (of the mip CSR)
    /// is not writable using a CSR instruction but is modifiable.
    void setPokeMask(URV mask)
    { pokeMask_ = mask; }

    /// Mark register as a debug-mode register. Accessing a debug-mode
    /// register when the processor is not in debug mode will trigger an
    /// illegal instruction exception.
    void setIsDebug(bool flag)
    { debug_ = flag; }

    /// Mark register as implemented.
    void setImplemented(bool flag)
    { implemented_ = flag; }

    /// Mark register as disabled by user configuration.
    void setUserDisabled(bool flag)
    { userDisabled_ = flag; }

    /// Return true if register is disabled by user configuration.
    bool isUserDisabled() const
    { return userDisabled_; }

    /// Return true if register is explicitly enabled by user configuration.
    bool isUserEnabled() const
    { return userEnabled_; }

    /// Set initial value.
    void setInitialValue(URV v)
    { initialValue_ = v; }

    /// Mark register as defined.
    void setDefined(bool flag)
    { defined_ = flag; }

    /// True if this is a hypervisor register. Hypervisor registers
    /// are not available in VS/VU (virtual-supervisor) mode.
    void setHypervisor(bool flag)
    { hyper_ = flag; }

    /// Mark this CSR as mapping to another CSR when accessed in virtual mode (V=1). The
    /// target CSR is the one whose number is 0x100 more than that of this CSR (standard
    /// S to VS mapping, e.g. SEPC to VSEPC).
    void setMapsToVirtual(bool flag)
    {
      mapsToVirtual_ = flag;
      virtNum_ = CsrNumber(unsigned(number_) + 0x100);
    }

    bool isDefined() const
    { return defined_; }

    void pokeNoMask(URV v)
    { *valuePtr_ = v; }

    void setReadMask(URV mask)
    { readMask_ = mask; }

    /// Set the value of this register to the given value x honoring the write and poke
    /// masks (defined at construction): Set the ith bit of this register to the ith bit
    /// of the given value x if the ith bit of the write and poke masks is 1; otherwise,
    /// leave the ith bit unmodified. This is the interface used by the CSR instructions.
    void write(URV x)
    {
      if (not hasPrev_)
	{
	  prev_ = *valuePtr_;
	  hasPrev_ = true;
	}
      for (auto func : preWrite_)
        func(*this, x);

      URV mask = pokeMask_ & writeMask_;
      URV newVal = (x & mask) | (*valuePtr_ & ~mask);
      *valuePtr_ = newVal;

      for (auto func : postWrite_)
        func(*this, newVal);
    }

    /// Similar to the write method but honoring only the poke mask. This is the interface
    /// used by non-csr instructions to change modifiable (but not writable through CSR
    /// instructions) bits of this register.
    void poke(URV x)
    {
      for (auto func : prePoke_)
        func(*this, x);

      URV newVal = (x & pokeMask_) | (*valuePtr_ & ~pokeMask_);
      *valuePtr_ = newVal;

      for (auto func : postPoke_)
        func(*this, newVal);
    }

    /// Return the value of this register before last sequence of
    /// writes. Return current value if no writes since
    /// clearLastWritten.
    URV prevValue() const
    { return hasPrev_? prev_ : read(); }

    /// set the given value as the previous value of this CSR if its previous value is not
    /// already saved.
    void setPrev(URV val)
    {
      if (hasPrev_)
        return;
      prev_ = val;
      hasPrev_ = true;
    }

    /// Clear previous value recorded by first write since
    /// clearLastWritten.
    void clearLastWritten()
    { hasPrev_ = false; }

    void setFields(const std::vector<Field>& fields)
    { fields_ = fields; }

    std::vector<Field> getFields() const
    { return fields_; }

    bool field(std::string_view field, URV& val) const
    {
      unsigned start = 0;
      for (auto& f : fields_)
        {
          if (f.field == field)
            {
              URV mask = ((1 << f.width) - 1) << start;
              val = (value_ & mask) >> start;
              return true;
            }
          start += f.width;
        }
      return false;
    }

  private:

    std::string name_{};
    CsrNumber number_{};
    bool mandatory_ = false;     // True if mandated by architecture.
    bool implemented_ = false;   // True if register is implemented.
    bool userDisabled_ = false;  // True if disabled by user in config file.
    bool userEnabled_ = false;   // True if marked as existing by user in config file.
    bool hyper_ = false;         // True if hypervisor CSR.
    bool mapsToVirtual_ = false; // True if CSR maps to a virtual supervisor CSR.
    CsrNumber virtNum_{};        // CSR mapped to in virtual mode if mapsToVirtual_.
    bool defined_ = false;
    bool debug_ = false;         // True if this is a debug-mode register.
    bool aia_ = false;           // True if this an AIA CSR.
    URV initialValue_ = 0;
    PrivilegeMode privMode_ = PrivilegeMode::Machine;
    URV value_ = 0;
    URV prev_ = 0;
    bool hasPrev_ = false;
    bool isHigh_ = false;        // True if this is the high half of another CSR (rv32).
    bool isLow_ = false;         // True if this is the low half of another CSR (rv32).
    bool illTrapInVirt_ = false;
    bool virtTrapInVirt_ = false;

    // Number of high/low csr corresponding to this CSR. Valid if isLow_ or isHigh_ is
    // true (rv32).
    CsrNumber peer_{};

    // This will point to value_ except when shadowing the value of
    // some other register.
    URV* valuePtr_ = nullptr;

    URV writeMask_ = ~URV(0);
    URV pokeMask_ = ~URV(0);
    URV readMask_ = ~URV(0);  // Used for sstatus.

    std::vector<std::function<void(Csr<URV>&, URV)>> postPoke_{};
    std::vector<std::function<void(Csr<URV>&, URV)>> postWrite_{};

    std::vector<std::function<void(Csr<URV>&, URV&)>> prePoke_{};
    std::vector<std::function<void(Csr<URV>&, URV&)>> preWrite_{};

    std::vector<std::function<void(Csr<URV>&)>> postReset_{};

    // Optionally define fields within a CSR with name and widths
    std::vector<Field> fields_{};
  };


  /// Model the control and status register set.
  template <typename URV>
  class CsRegs
  {
  public:

    friend class Hart<uint32_t>;
    friend class Hart<uint64_t>;

    CsRegs(const PmpManager& pmpMgr, const PmaManager& pmaMgr);
    
    ~CsRegs();

    CsRegs(const CsRegs &) = delete;

    /// Return pointer to the control-and-status register
    /// corresponding to the given name or nullptr if no such
    /// register.
    Csr<URV>* findCsr(std::string_view name);

    /// Return pointer to the control-and-status register
    /// corresponding to the given number or nullptr if no such
    /// register.
    Csr<URV>* findCsr(CsrNumber number);

    const Csr<URV>* findCsr(CsrNumber number) const;

    /// Read given CSR on behalf of a CSR instruction (e.g. csrrw)
    /// into value returning true on success.  Return false leaving
    /// value unmodified if there is no CSR with the given number or
    /// if the CSR is not implemented or if it is not accessible by
    /// the given mode.
    bool read(CsrNumber number, PrivilegeMode mode, URV& value) const;

    /// Write given CSR on behalf of a CSR instruction (e.g. csrrw)
    /// returning true on success. Return false writing nothing if
    /// there is no CSR with the given number or if the CSR is not
    /// implemented or if it is not accessible by the given mode.
    bool write(CsrNumber number, PrivilegeMode mode, URV value);

    /// Return true if given register is writable by a CSR instruction
    /// in the given privilege and virtual mode.
    bool isWriteable(CsrNumber number, PrivilegeMode mode, bool virtMode) const;

    /// Return true if this is a high-half of a CSR (e.g. MSTATUSH is
    /// the high half of MSTATUS).
    bool isHighHalf(CsrNumber number) const
    {
      const Csr<URV>* csr = getImplementedCsr(number, virtMode_);
      return csr ? csr->isHighHalf() : false;
    }

    /// Return true if given register is readable by a CSR instruction
    /// in the given privilege and virtual modes.
    bool isReadable(CsrNumber number, PrivilegeMode pm, bool virtMode) const;

    /// Fill the nums vector with the numbers of the CSRs written by
    /// the last instruction.
    void getLastWrittenRegs(std::vector<CsrNumber>& csrNums) const
    {
      csrNums = lastWrittenRegs_;
    }

    /// Fill the nums vector with the numbers of the CSRs and triggers
    /// written by the last instruction.
    void getLastWrittenRegs(std::vector<CsrNumber>& csrNums,
			    std::vector<unsigned>& triggerNums) const
    {
      csrNums = lastWrittenRegs_;
      triggers_.getLastWrittenTriggers(triggerNums);
    }

    /// Return the previous (prior to last executed instruction) value of the given csr.
    URV lastCsrValue(CsrNumber csrn)
    {
      auto csr = findCsr(csrn);
      return csr->prevValue();
    }

    /// Associate an IMSIC with this register file.
    void attachImsic(std::shared_ptr<TT_IMSIC::Imsic> imsic)
    {
      imsic_ = std::move(imsic);
      updateStateenMasks();  // IMSIC bit of mstateen0/hstateen0 depends on imsic_.
    }

    /// Associate an ACLIC with this register file.
    void attachAclic(std::shared_ptr<TT_ACLIC::Aclic> aclic)
    {
      aclic_ = std::move(aclic);
      // Narrow mithreshold/sithreshold write masks to the implemented ipriolen bits.
      URV threshMask = (URV(1) << (aclic_->ipriolen() + 1)) - 1;
      for (auto csrn : { CsrNumber::MITHRESHOLD, CsrNumber::SITHRESHOLD } )
        {
          auto csr = findCsr(csrn);
          if (csr)
            {
              csr->setWriteMask(threshMask);
              csr->setPokeMask(threshMask);
              csr->setReadMask(threshMask);
            }
        }
      // Make bit 53 (ACLIC) of mstateen0/hstateen0 writable per ACLIC spec.
      updateStateenMasks();
    }

    /// Return true if the given CSR number corresponds to a custom CSR (See table 3 of
    /// section 2.2 of the privileged spec version 20241017).
    bool isCustomCsr(CsrNumber num) const;

    /// Return the effective MIP value: MVIP, the external sei-pin and the interrupt
    /// generator's pending bits ored into internal value of MIP.
    URV effectiveMip() const
    {
      URV mip = overrideWithSeiPinAndMvip(peekMipRaw());
      return mip | intGenMip();
    }

    /// Set the MIP bits (MEIP, SEIP, MSIP, SSIP) driven by the interrupt generator.
    void setIntGenPins(URV pins)
    { intGenPins_ = pins; }

    /// Return the MIP bits driven by the interrupt generator.
    URV intGenPins() const
    { return intGenPins_; }

    /// Return the MIP bits driven by the interrupt generator that read as set: SEIP and
    /// SSIP only with supervisor mode.
    URV intGenMip() const
    {
      if (superEnabled_)
        return intGenPins_;
      return intGenPins_ & ~((URV(1) << URV(InterruptCause::S_EXTERNAL)) |
                             (URV(1) << URV(InterruptCause::S_SOFTWARE)));
    }

    /// Return the effective SIP value: take aliasing to MVIP into consideration
    /// when AIA is enabled.
    URV effectiveSip() const
    {
      URV mip = effectiveMip();
      // Read value of MIP/SIP is masked by MIDELG.
      URV sip = mip & peekMideleg();
      if (aiaEnabled_ and superEnabled_)
        {
          // Where mideleg is 0 and mvien is 1, sip becomes an alias to mvip.
          URV mvip = peekMvip() & ~peekMideleg() & peekMvien();
          sip |= mvip;
        }
      return sip;
    }

    /// Return the effective VSIP value.
    URV effectiveVsip() const
    {
      URV sip = effectiveSip();
      URV vsip = sip & peekHideleg();
      if (aiaEnabled_ and superEnabled_)
        {
          URV hvip = peekHvip() & ~peekHideleg() & peekHvien();
          vsip |= hvip;
        }
      return vsip;
    }

    /// In RV64, set value to the value of the given CSR returning true on success and
    /// false if the given CSR is not implemented. In RV32, if the given CSR has a
    /// corresponding high CSR (e.g. MSTATUS has MSTATUSH), then read the pair of CSRs
    /// putting their values in value (with low in the least sig 32 bits of value)
    /// returning true on success and false on failure; otherwise (no corresponding high
    /// CSR), put the value of the given CSR, zero extended to 64-bits, in value.
    ///
    /// This is useful for CSRs like HSTATEEN0 where, in RV32, we sometimes need bits from
    /// HSTATEEN0H and sometimes from HSTATEEN0. We get both of them with this method and
    /// so that calling this can be exactly the same for RV32 and RV64.
    bool read64(CsrNumber num, uint64_t& value) const;

    /// In RV64 return value of given CSR or 0 if that CSR is not implemented.  In RV32,
    /// return the value the given CSR. If CSR has a corresponding high CSR (MSTATUS has
    /// MSTATUSH), then return the value in both CSRs with the high CSR value in the most
    /// sig 32 bits.
    uint64_t read64(CsrNumber num) const;

    /// Return true unless the value sel of the given xISELECT CSR is a custom value (most
    /// significant bit set) or one that another active extension owns: ACLIC, and for
    /// SISELECT/VSISELECT also CTR (see isCtrSelect) and Smcdeleg.
    bool isImsicSelectStrict(CsrNumber iselect, URV sel) const;

    /// Return true if sel is in the range 0x30-0x3F of the machine- and supervisor-level
    /// iprio arrays.
    static bool isIprioArraySelect(URV sel)
    { return sel >= 0x30 and sel <= 0x3f; }

    /// Return the value of MISELECT.
    URV peekMiselect() const
    { return peek(CsrNumber::MISELECT); }

    /// Return true if the given SISELECT/VSISELECT value names a CTR logical entry
    /// (0x200-0x2FF) and Smctr or Ssctr is enabled. Such selects are owned by CTR and
    /// must never be treated as IMSIC (or ACLIC) selects, with or without an IMSIC.
    bool isCtrSelect(URV sel) const;

    /// Return true if the given SISELECT value is in the Smcdeleg range (0x40-0x5F) and
    /// Smcdeleg is enabled. Such selects are owned by Smcdeleg: sireg* access counter
    /// state, never the IMSIC (or ACLIC), with or without an IMSIC.
    bool isCounterDelegSelect(URV sel) const;

    /// Return the CSR that the given sireg* CSR reaches at the given SISELECT value through
    /// Smcdeleg (MINSTRET for SIREG at 0x42, MHPMEVENT3 for SIREG2 at 0x43), or the given
    /// CSR if it reaches none.
    CsrNumber counterDelegTarget(CsrNumber num, URV sel) const;

    /// Return true if the given xISELECT value is in the range of values associated with
    /// PMA setting ix to the index of the selected register (0 for PMACFG0, 1 for
    /// PMACFG1, ...). Otherwise, Return false leaving ix unmodified.
    static bool isPmaSelect(URV sel, unsigned& ix)
    {
      auto i = (sel << 1) >> 1;  // Clear most sig bit.
      bool custom = i != sel;    // Most sig bit set.
      if (not custom or i > 0x3f)
        return false;
      ix = i;
      return true;
    }

    /// Return true if the given xISELECT value is in the range of values associated with
    /// PMA.
    static bool isPmaSelect(URV sel)
    {
      auto i = (sel << 1) >> 1;  // Clear most sig bit.
      bool custom = i != sel;    // Most sig bit set.
      return custom and i <= 0x3f;
    }

    /// Fast peek method for MIP. Returns the raw value of MIP. Contributions of MVIP and
    /// the external sei-pin are not included. For those, use effectiveMip.
    URV peekMipRaw() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MIP));
      return csr.read();
    }

    /// When flag is true, access to an *ireg* CSR (mireg/sireg/vsireg, including
    /// windows 2-6) while the corresponding *iselect* contains an unimplemented or
    /// out-of-bounds index is a no-op: reads yield zero and writes are ignored.
    /// When false (default), such accesses raise an illegal (or virtual) instruction
    /// exception as recommended by the spec.
    void enableNopIregOnOobIselect(bool flag)
    { nopIregOnOobIselect_ = flag; }

    /// Return true if *IREG access with out of bounds *ISELECT is a no-nop.
    bool nopIregOnOobIselect() const
    { return nopIregOnOobIselect_; }

    /// Define the key that seeds a SEED read's entropy (empty: draw host entropy). It must be
    /// fixed for a given architectural read, or reruns and PerfApi's execute/retire steps diverge.
    void setSeedKeySource(std::function<uint64_t()> source)
    { seedKeySource_ = std::move(source); }

    /// Set value to the value of the indirect CSR having the given CSR number and indexed
    /// by the given index value returning true on success and false if csrn/index do not
    /// select an implemented CSR. The CSR number must be one of MIREG-MIREG6,
    /// SIREG-SIREG6, or VSIREG-VSIREG6. The index must be one of the indices allocated by
    /// a feature that uses indirect CSRs.  For example, to peek PMACFG1, we would use:
    ///    peekIndirectCsr(CsrNumber::MIREG, 0x8000000000000000, value);
    /// and to peek PMACFG32, we would use:
    ///    peekIndirectCsr(CsrNumber::MIREG, 0x8000000000000020, value);
    bool peekIndirectCsr(CsrNumber csrn, URV index, URV& value) const;

    /// Return true if given CSR is a custom CSR that is implemented and that is
    /// configured to cause a trap when accessed in virtual-mode and return false
    /// otherwise. If true is returned then set illegal to true if an illegal instruction
    /// trap should be taken; otherwise, set illegal to false in which case a virtual
    /// instruction trap should be taken.
    bool trapsInVirtualMode(CsrNumber num, bool& illegal) const
    {
      if (unsigned(num) >= regs_.size())
        return false;

      auto& csr = regs_.at(unsigned(num));
      if (not isCustomCsr(num) or not csr.isImplemented())
        return false;

      if (csr.illegalTrapInVirtualMode())
        {
          illegal = true;
          return true;
        }
      if (csr.virtualTrapInVirtualMode())
        {
          illegal = false;
          return true;
        }

      return false;
    }

  protected:

    // Configure guest interrupts in HGEIE and HGEIP
    void updateGuestInterruptMasks();

    /// Advance a csr number by the given amount (add amount to number).
    static CsrNumber advance(CsrNumber csrn, uint32_t amount)
    { return CsrNumber(uint32_t(csrn) + amount); }

    /// Advance a csr number by the given amount (add amount to number).
    static CsrNumber advance(CsrNumber csrn, int32_t amount)
    { return CsrNumber(uint32_t(csrn) + amount); }

    /// Similar to read but returned value is sign extended: sign bit is bit
    /// corresponding to most significant set bit in write mask of CSR.
    bool readSignExtend(CsrNumber number, PrivilegeMode mode, URV& value) const;

    /// Define csr with given name and number. Return pointer to csr
    /// on success or nullptr if given name is already in use or if the
    /// csr number is out of bounds or if it is associated with an
    /// already defined CSR.
    Csr<URV>* defineCsr(std::string name, CsrNumber number,
			bool mandatory, bool implemented, URV value,
			URV writeMask, URV pokeMask, bool quiet = false);

    /// Return pointer to CSR with given number. Return nullptr if
    /// number is out of bounds or if corresponding CSR is not
    /// implemented.
    Csr<URV>* getImplementedCsr(CsrNumber num)
    {
      auto ix = size_t(num);
      if (ix >= regs_.size()) return nullptr;
      Csr<URV>* csr = &regs_.at(ix);
      return csr->isImplemented() ? csr : nullptr;
    }

    /// Return pointer to CSR with given number. Return nullptr if
    /// number is out of bounds or if corresponding CSR is not
    /// implemented.
    const Csr<URV>* getImplementedCsr(CsrNumber num) const
    {
      auto ix = size_t(num);
      if (ix >= regs_.size()) return nullptr;
      const Csr<URV>* csr = &regs_.at(ix);
      return csr->isImplemented() ? csr : nullptr;
    }

    /// Similar to getImplementedCsr except that when virtualMode is true:
    /// Supervisor CSRs are remapped to the virtual supervisor counterparts.
    Csr<URV>* getImplementedCsr(CsrNumber num, bool virtualMode);

    /// Const version.
    const Csr<URV>* getImplementedCsr(CsrNumber num, bool virtualMode) const;

    /// Enable/disable matching all addresses in a load/store access for debug triggering.
    void configAllDataAddrTrigger(bool flag)
    { triggers_.enableAllDataAddrMatch(flag); }

    /// Enable/disable matching all addresses in a instruction fetch access for debug
    /// triggering.
    void configAllInstrAddrTrigger(bool flag)
    { triggers_.enableAllInstrAddrMatch(flag); }

    /// Enable/disable matching all addresses in a load/store access for debug triggering
    /// and a particular match type.
    void configAllDataAddrTrigger(unsigned matchType, bool flag)
    { triggers_.enableAllDataAddrMatch(matchType, flag); }

    /// Enable/disable matching all addresses in a instruction fetch access for debug
    /// triggering.
    void configAllInstrAddrTrigger(unsigned matchType, bool flag)
    { triggers_.enableAllInstrAddrMatch(matchType, flag); }

    /// Enable triggers.
    void enableSdtrig(bool flag);

    /// Enable use of TCONTROL to control firing of triggers in machine mode.
    void enableTcontrol(bool flag)
    {
      triggers_.enableTcontrol(flag);
      updateMedelegBreakpoint();
      updateTcontrolFields();
    }

    /// Without TCONTROL (Sdtrig reentrancy option 1, trigger_use_tcontrol false), the
    /// MTE and MPTE fields of the TCONTROL CSR are not implemented: they read zero and are
    /// not updated by traps and mret.
    void updateTcontrolFields();

    /// With TCONTROL (Sdtrig reentrancy option 2), bit 3 (breakpoint) of MEDELEG is
    /// read-only zero.
    void updateMedelegBreakpoint();

    /// When true, mscontext (0x7aa) is an alias of scontext (debug spec 5.7.10).
    /// It is implemented only while scontext is implemented, and is accessible from
    /// S/HS, M, and Debug mode, but not from VS or VU.
    void enableMscontext(bool flag);

    /// When true, writes of an unsupported privilege encoding to mstatus.MPP,
    /// mnstatus.MNPP or dcsr.PRV/V map to the least-privileged implemented mode (legacy
    /// Whisper). When false (default), keep the previous field value if it is
    /// still legal (RTL WARL).
    void setMapIllegalPrivilegeToLowest(bool flag)
    { mapIllegalPrivilegeToLowest_ = flag; }

    /// Enable STEE (static trusted execution env)
    void enableStee(bool flag);

    /// Return true if one or more debug triggers are enabled.
    bool hasActiveTrigger() const
    { return triggers_.hasActiveTrigger(); }

    /// Return true if one or more instruction (execution) debug triggers
    /// are enabled.
    bool hasActiveInstTrigger() const
    { return triggers_.hasActiveInstTrigger(); }

    /// Get the values of the three components of the given debug
    /// trigger. Return true on success and false if trigger is out of
    /// bounds.
    bool peekTrigger(unsigned trigger, uint64_t& data1, uint64_t& data2,
                     uint64_t& data3) const
    { return triggers_.peek(trigger, data1, data2, data3); }

    /// Get the values of the three components of the given debug
    /// trigger as well as the components write and poke masks. Return
    /// true on success and false if trigger is out of bounds.
    bool peekTrigger(unsigned trigger,
                     uint64_t& data1, uint64_t& data2, uint64_t& data3,
		     uint64_t& wm1, uint64_t& wm2, uint64_t& wm3,
		     uint64_t& pm1, uint64_t& pm2, uint64_t& pm3) const
    { return triggers_.peek(trigger, data1, data2, data3, wm1, wm2, wm3,
			    pm1, pm2, pm3); }

    /// Set the values of the three components of the given debug
    /// trigger. Return true on success and false if trigger is out of
    /// bounds.
    bool pokeTrigger(URV trigger, URV data1, URV data2, URV data3)
    { return triggers_.poke(trigger, data1, data2, data3); }

    /// Return true if any of the load (if isLoad) or store (if isStore) triggers trips. A
    /// load/store trigger trips if it matches the given address and timing and if all the
    /// remaining triggers in its chain have tripped. Set the local-hit bit of any
    /// load/store trigger that matches. If a matching load/store trigger causes its chain
    /// to trip, then set the hit bit of all the triggers in that chain.
    bool ldStAddrTriggerHit(URV addr, unsigned size, TriggerTiming t, bool isLoad,
                            bool isStore, PrivilegeMode mode, bool virtMode, bool ie,
                            URV& hitAddr)
    {
      bool chainHit =
        triggers_.ldStAddrTriggerHit(addr, size, t, isLoad, isStore, mode, virtMode, ie,
                                     textraContext(virtMode), hitAddr);
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
      return chainHit;
    }

    /// Similar to ldStAddrTriggerHit but for data match.
    bool ldStDataTriggerHit(URV data, unsigned size, TriggerTiming t, bool isLoad,
                            PrivilegeMode mode, bool virtMode, bool ie)
    {
      bool chainHit =
        triggers_.ldStDataTriggerHit(data, size, t, isLoad, mode, virtMode, ie,
                                     textraContext(virtMode));
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
      return chainHit;
    }

    /// Similar to ldStAddrTriggerHit but for instruction address.
    bool instAddrTriggerHit(URV addr, unsigned size, TriggerTiming t, PrivilegeMode mode,
                            bool virtMode, bool ie, URV& hitAddr)
    {
      bool chainHit = triggers_.instAddrTriggerHit(addr, size, t, mode, virtMode, ie,
                                                   textraContext(virtMode), hitAddr);
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
      return chainHit;
    }

    /// Similar to instAddrTriggerHit but for instruction opcode.
    bool instOpcodeTriggerHit(URV opcode, TriggerTiming t, PrivilegeMode mode,
                              bool virtMode, bool ie)
    {
      bool chainHit = triggers_.instOpcodeTriggerHit(opcode, t, mode, virtMode, ie,
                                                     textraContext(virtMode));
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
      return chainHit;
    }

    /// Same as Triggers::intTriggerHit, and record the TDATA1 change of the selected
    /// trigger.
    bool intTriggerHit(URV cause, PrivilegeMode mode, bool virtMode, PrivilegeMode handlerMode,
                       bool ie, bool& enterDebug, bool isNmi = false)
    {
      bool fire = triggers_.intTriggerHit(cause, mode, virtMode, handlerMode, ie,
                                          textraContext(virtMode), enterDebug, isNmi);
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
      return fire;
    }

    /// Same as intTriggerHit but for exception triggers.
    bool expTriggerHit(URV cause, PrivilegeMode mode, bool virtMode, PrivilegeMode handlerMode,
                       bool ie, bool& enterDebug)
    {
      bool fire = triggers_.expTriggerHit(cause, mode, virtMode, handlerMode, ie,
                                          textraContext(virtMode), enterDebug);
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
      return fire;
    }

    /// Return the hart state that the tdata3 conditions of a trigger depend on when the
    /// hart runs with the given virtual mode (V bit).
    TextraContext<URV> textraContext(bool virtMode) const
    {
      TextraContext<URV> context;
      context.mcontext = regs_.at(size_t(CsrNumber::MCONTEXT)).read();
      context.scontext = regs_.at(size_t(CsrNumber::SCONTEXT)).read();
      auto satpNum = virtMode ? CsrNumber::VSATP : CsrNumber::SATP;
      context.asid = SatpFields<URV>(regs_.at(size_t(satpNum)).read()).bits_.ASID;
      context.vmid = HgatpFields<URV>(regs_.at(size_t(CsrNumber::HGATP)).read()).bits_.VMID;
      context.hyperEnabled = hyperEnabled_;
      return context;
    }

    void evaluateIcountTrigger(PrivilegeMode mode, bool virtMode, bool ie, bool skipModified)
    {
      triggers_.evaluateIcount(mode, virtMode, ie, skipModified, textraContext(virtMode));
      auto tselect = peek(CsrNumber::TSELECT);
      if (triggers_.getLocalHit(tselect))
	recordWrite(CsrNumber::TDATA1);  // Hit bit in TDATA1 changed.
    }

    /// Return true if a pending icount trigger can fire clearing its pending status.
    bool icountTriggerFired(PrivilegeMode mode, bool virtMode, bool ie)
    {
      return triggers_.icountTriggerFired(mode, virtMode, ie, textraContext(virtMode));
    }

    /// Set pre and post to the count of "before"/"after" triggers
    /// that tripped by the last executed instruction.
    void countTrippedTriggers(unsigned& pre, unsigned& post) const
    { triggers_.countTrippedTriggers(pre, post); }

    /// Set change to the components of the given trigger that were changed by the last
    /// executed instruction. Each entry is a component number (e.g. TDATA1, TINFO, ...)
    /// with the corresponding value.
    void getTriggerChange(URV trigger, std::vector<std::pair<CsrNumber, uint64_t>>& change) const
    {
      change.clear();
      std::vector<std::pair<TriggerOffset, uint64_t>> temp;
      triggers_.getTriggerChange(trigger, temp);
      for (auto& tempPair : temp)
	{
	  auto offset = tempPair.first;
	  auto val = tempPair.second;
	  auto csrn = CsrNumber(unsigned(offset) + unsigned(CsrNumber::TDATA1));
	  change.emplace_back(csrn, val);
	}
    }

    /// Associate given event number with given counter.  Subsequent
    /// calls to Hart::updatePerofrmanceCounters will cause given
    /// counter to count up by 1 if enabled for the hart privilege
    /// mode.  Return true on success. Return false if counter number
    /// is out of bounds. The mask parameter is a bit-field
    /// corresponding to the privilege modes for which the event is
    /// enabled (see PerfRegs::PrivModeMask and privModeToMask).
    bool assignEventToCounter(uint64_t event, unsigned counter, uint32_t mask)
    { return mPerfRegs_.assignEventToCounter(event, counter, mask); }

    bool applyPerfEventAssign()
    { return mPerfRegs_.applyPerfEventAssign(); }

    bool hasEnterDebugModeTripped() const
    { return triggers_.hasEnterDebugModeTripped(); }

    bool hasBreakpTripped() const
    { return triggers_.hasBreakpTripped(); }

    /// Set value to the value of the given register returning true on
    /// success and false if number is out of bound. Peeks register assuming
    /// virtMode.
    [[nodiscard]] bool peek(CsrNumber number, URV& value, bool virtMode) const;

    /// Set value to the value of the given register returning true on
    /// success and false if number is out of bound.
    [[nodiscard]] bool peek(CsrNumber number, URV& value) const
    { return peek(number, value, virtMode_); }

    /// Return the value of the given register, return 0 if register is not implemented or
    /// is out of bounds.
    URV peek(CsrNumber number) const
    {
      URV val = 0;
      if (peek(number, val))
        return val;
      return 0;
    }

    /// Set register to the given value masked by the poke mask. A
    /// read-only register can be changed this way as long as its poke
    /// mask is non-zero. Return true on success and false if number is
    /// out of bounds.
    bool poke(CsrNumber number, URV value, bool virtMode);

    /// Same as above, but uses current virtual mode.
    bool poke(CsrNumber number, URV value)
    { return poke(number, value, virtMode_); }

    /// Reset all CSRs to their initial (power-on) values.
    void reset();

    /// Configure CSR. Return true on success and false on failure.
    bool configCsr(std::string_view name, bool implemented, URV resetValue,
                   URV mask, URV pokeMask);

    /// Configure CSR. Return true on success and false on failure. Mark non-implemented
    /// csr (implemented == false) as user-disabled so that internal code cannot enable
    /// them.
    bool configCsrByUser(std::string_view name, bool implemented, URV resetValue,
			 URV mask, URV pokeMask, bool isDebug, bool isHExt);

    /// Configure CSR. Return true on success and false on failure.
    bool configCsr(CsrNumber csr, bool implemented, URV resetValue,
                   URV mask, URV pokeMask);

    /// Configure machine mode performance counters returning true on
    /// success and false on failure. N consecutive counters starting
    /// at MHPMCOUNTER3/MHPMCOUNTER3H are made read/write. The
    /// remaining counters are made read only. For each counter that
    /// is made read-write the corresponding MHPMEVENT is made
    /// read-write. The cof flag indicates that counter overflow
    /// extension is enabled.
    bool configMachineModePerfCounters(unsigned numCounters, bool cof);

    /// Configure user mode performance counters returning true on
    /// success and false on failure. N cannot exceed the number of
    /// machine mode performance registers. First N performance
    /// counters are configured as readable, the remaining ones are
    /// made read-zero.
    bool configUserModePerfCounters(unsigned numCounters);

    /// Helper to write method. Update frm/fflags after fscr is written.
    /// Update fcsr after frm/fflags is written.
    void updateFcsrGroupForWrite(CsrNumber number, URV value);

    /// Helper to poke method. Update frm/fflags after fscr is poked.
    /// Update fcsr after frm/fflags is poked.
    void updateFcsrGroupForPoke(CsrNumber number, URV value);

    /// Helper to write method. Update vxrm/vxsat after vscr is written.
    /// Update vcsr after vxrm/vxsat is written.
    void updateVcsrGroupForWrite(CsrNumber number, URV value);

    /// Helper to poke method. Update vxrm/vxsat after vscr is poked.
    /// Update vcsr after vxrm/vxsat is poked.
    void updateVcsrGroupForPoke(CsrNumber number, URV value);

    /// Helper to construtor. Define machine-mode CSRs
    void defineMachineRegs();

    /// Helper to construtor. Define supervisor-mode CSRs
    void defineSupervisorRegs();

    /// Helper to construtor. Define user-mode CSRs
    void defineUserRegs();

    /// Helper to constructor. Define hypervisor CSRs.
    void defineHypervisorRegs();

    /// Helper to construtor. Define debug-mode CSRs
    void defineDebugRegs();

    /// Helper to construtor. Define vector CSRs
    void defineVectorRegs();

    /// Helper to construtor. Define floating point CSRs
    void defineFpRegs();

    /// Helper to construtor. Define advanced interrupt architecture CSRs
    void defineAiaRegs();

    /// Helper to construtor. Define Mstateen extension CSRs
    void defineStateEnableRegs();

    /// Helper to constructor. Define SEED CSR.
    void defineEntropyReg();

    /// Helper to constructor. Define PMA CSRs.
    void definePmaRegs();

    /// Helper to construction. Define STEE (static trusted execution) CSRs
    void defineSteeRegs();

    /// Helper to constructor. Define SSP CSR.
    void defineSsRegs();

    /// Helper to constructor. Define ACLIC CSRs.
    void defineAclicRegs();

    /// Helper to constructor. Define Smcntrpmf CSRs. Smcntrpmf extension: privilege mode
    /// filtering for MCYCLE/MINSTRET.
    void defineSmcntrpmfRegs();

    /// Set the store error address capture register. Return true on
    /// success and false if register is not implemented.
    bool setStoreErrorAddrCapture(URV value);

    /// The the supervisor interrupt external pin.
    void setSeiPin(bool flag)
    { seiPin_ = flag; }

    /// Set/clear the supervisor external interrupt signal of an APLIC domain in direct
    /// delivery mode. Like the pin, it is ORed into the read value of MIP.SEIP.
    void setAplicSei(bool flag)
    { aplicSei_ = flag; }

    /// Set/clear the machine external interrupt signal of an APLIC domain in direct
    /// delivery mode. It is ORed into the read value of MIP.MEIP (aia IMSIC.adoc: when
    /// eidelivery is 0x40000000 the APLIC supplies the interrupts pending at this level)
    /// and is kept apart from the bit that the IMSIC drives.
    void setAplicMei(bool flag)
    { aplicMei_ = flag; }

    /// Return true if given number corresponds to an implemented CSR.
    bool isImplemented(CsrNumber num) const
    {
      auto ix = size_t(num);
      return ix< regs_.size() and regs_.at(ix).isImplemented();
    }

    /// Update the user level counter privilege. This is called after
    /// a write/poke to MCOUNTEREN/SCOUNTEREN/HCOUNTEREN.
    /// Also update read/write masks of SCOUNTINHIBIT.
    void updateCounterPrivilege();

    /// Update MVIP aliasing bits. This is called after a write/poke to
    /// MIP. Returns true if successful.
    bool updateVirtInterrupt(URV value, bool poke);

    /// Enter/exit debug mode based given a flag value of true/false.
    void enterDebug(bool flag)
    { debugMode_ = flag; }

    /// Return true if hart (and this register file) are in debug mode.
    bool inDebugMode() const
    { return debugMode_; }

    /// Called after writing given csr to update aliased bits in other
    /// hypervisor related CSRs.
    void hyperWrite(Csr<URV>* csr);

    /// Called after poking given csr to update aliased bits in other
    /// hypervisor related CSRs.
    void hyperPoke(Csr<URV>* csr);

    bool readTrigger(CsrNumber number, PrivilegeMode mode, URV& value) const;

    bool peekTrigger(CsrNumber number, PrivilegeMode mode, URV& value) const;

    bool writeTrigger(CsrNumber number, PrivilegeMode mode, URV value);

    bool pokeTrigger(CsrNumber number, URV value);

    // Read the *topi register. vstopi applies the hvictl priority determination. Set hvi
    // if the vstopi interrupt is injected through hvictl. Bits set in vsDeferred (MIP bit
    // positions) are removed from the vstopi candidates, so the result is the top
    // interrupt among those the test-bench has not deferred.
    bool readTopi(CsrNumber number, URV& value, bool virtMode, bool& hvi,
                  URV vsDeferred = 0) const;

    // Read mtopsi/stopsi (Smidctrl): top signed-interrupt-id + 9-bit IPRIO.
    // Arbitrates between top external (ACLIC) and top major (mip&mie).  SIID
    // is positive for external (= minor IID) and two's-complement-negative for
    // major (= -major_iid).  When no interrupt is pending+enabled, returns
    // SIID=0, IPRIO = xithreshold.iprio (per spec §Smnip).
    bool readTopsi(bool isMachine, URV& value) const;

    // Write mtopsi/stopsi (claim): (1) write source[16:8] to xithreshold.iprio,
    // (2) clear pending bit of reported interrupt, (3) raise xithreshold.iprio
    // to reported IPRIO.
    bool writeTopsi(bool isMachine, URV value);

    bool setCsrFields(CsrNumber number, const std::vector<typename Csr<URV>::Field>& fields)
    {
      auto csr = findCsr(number);
      if (not csr)
        return false;

      csr->setFields(fields);
      return true;
    }

    bool getCsrFields(CsrNumber number, std::vector<typename Csr<URV>::Field>& fields)
    {
      auto csr = findCsr(number);
      if (not csr)
        return false;

      fields = csr->getFields();
      return true;
    }

    /// Clear VSTART CSR. Record write if value changes.
    void clearVstart()
    {
      auto& csr = regs_.at(size_t(CsrNumber::VSTART));
      auto prev = csr.read();
      if (prev != 0)
	{
	  csr.write(0);
	  recordWrite(CsrNumber::VSTART);
	}
    }

    /// SEIP is the software-writable bit ORed with the pin and the APLIC signal.
    URV overrideWithSeiPin(URV ip) const
    {
      // The APLIC supplies MEIP only while the M file's eidelivery is 0x40000000.
      if (aplicMei_ and (not imsic_ or imsic_->machineDelivery() == 0x40000000))
        ip |= URV(1) << URV(InterruptCause::M_EXTERNAL);
      if (not superEnabled_)
        return ip;
      return ip |= URV(seiPin_ or aplicSei_) << URV(InterruptCause::S_EXTERNAL);
    }

    /// MIP is OR-ed with MVIP when MVIEN does not exist or is set to zero.
    URV overrideWithMvip(URV ip) const
    {
      if (not superEnabled_)
        return ip;

      if (aiaEnabled_)
        {
          URV mvien = peekMvien();
          if (mvien >> URV(InterruptCause::S_EXTERNAL) & 1)
            ip &= ~URV(1 << URV(InterruptCause::S_EXTERNAL));
          else
            {
              URV mvip = peekMvip();
              ip |= mvip & URV(1 << URV(InterruptCause::S_EXTERNAL));
            }
        }
      return ip;
    }

    /// Combines both effects of MVIP and SEI pin.
    URV overrideWithSeiPinAndMvip(URV ip) const
    {
      return overrideWithSeiPin(overrideWithMvip(ip));
    }

    /// Fast peek method for MVIP.
    URV peekMvip() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MVIP));
      const auto& mip = regs_.at(size_t(CsrNumber::MIP));
      // Special hack for RTL which applies mip bit 1 aliasing on
      // reads.
      URV mvien = peekMvien();
      URV mask = ~mvien & URV(0x2);
      URV value = (csr.read() & ~mask) | (mip.read() & mask);

      // If bit 5 is not writable, make 0.
      if ((mip.getWriteMask() & URV(0x20)) == 0)
        value &= ~URV(0x20);
      return value;
    }

    /// Fast peek method for MVIEN.
    URV peekMvien() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MVIEN));
      return csr.read();
    }

    /// Fast peek method for HGEIE.
    URV peekHgeie() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HGEIE));
      return csr.read();
    }

    /// Fast peek method for HGEIP.
    URV peekHgeip() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HGEIP));
      return csr.read();
    }

    /// Fast peek method for MIE.
    URV peekMie() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MIE));
      return csr.read();
    }

    /// Fast peek method for HVICTL.
    URV peekHvictl() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HVICTL));
      return csr.read();
    }

    /// Return the machine effective interrupt enable mask. This is
    /// MIE and-ed with non-delegated interrupts.
    URV effectiveMie() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MIE));
      const auto& mideleg = regs_.at(size_t(CsrNumber::MIDELEG));
      return csr.read() & ~mideleg.read();
    }

    /// Return the effective interrupt enable mask. This is
    /// SIE with mideleg and mvien delegated interrupts and
    /// not delegated by hideleg.
    URV effectiveSie() const
    {
      const auto& mie = regs_.at(size_t(CsrNumber::MIE));
      const auto& mvien = regs_.at(size_t(CsrNumber::MVIEN));
      const auto& mideleg = regs_.at(size_t(CsrNumber::MIDELEG));
      const auto& hideleg = regs_.at(size_t(CsrNumber::HIDELEG));
      return ((mie.read() & mideleg.read()) | (shadowSie_ & mvien.read() & ~mideleg.read())) & ~hideleg.read();
    }

    /// Return the effective interrupt enable mask. This is
    /// VSIE with hideleg and hvien delegated interrupts. 
    URV effectiveVsie() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::VSIE));
      const auto& mie = regs_.at(size_t(CsrNumber::MIE));
      const auto& mvien = regs_.at(size_t(CsrNumber::MVIEN));
      const auto& mideleg = regs_.at(size_t(CsrNumber::MIDELEG));
      const auto& hideleg = regs_.at(size_t(CsrNumber::HIDELEG));
      const auto& hvien = regs_.at(size_t(CsrNumber::HVIEN));

      // Bits 13 to 63 from SIE.
      URV hidVal = hideleg.read();
      URV sieVal = (mie.read() & mideleg.read()) | (shadowSie_ & mvien.read() & ~mideleg.read());
      // Where hideleg is 1 we want sie, else either 0 or vsip
      URV topBits = (sieVal & hidVal) | (csr.read() & hvien.read() & ~hidVal);
      topBits = (topBits >> 13) << 13;  // Clear bits 0 to 12

      URV value = ((csr.read() << 1) & URV(0xfff) & hidVal) | topBits;
      return value;
    }

    /// Fast peek method for MSTATUS
    URV peekMstatus() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MSTATUS));
      return csr.read();
    }

    /// Fast peek method for HSTATUS
    URV peekHstatus() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HSTATUS));
      return csr.read();
    }

    /// Fast peek method for HVIP
    URV peekHvip() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HVIP));
      return csr.read();
    }

    /// Fast peek method for HVIEN
    URV peekHvien() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HVIEN));
      return csr.read();
    }

    /// Fast peek method for SSTATUS or VSSTATUS
    URV peekSstatus(bool virtMode) const
    {
      if (virtMode)
	{
	  const auto& csr = regs_.at(size_t(CsrNumber::VSSTATUS));
	  return csr.read();
	}
      const auto& csr = regs_.at(size_t(CsrNumber::SSTATUS));
      return csr.read();
    }

    /// Fast peek method for VSTART.
    URV peekVstart() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::VSTART));
      return csr.read();
    }

    /// Fast peek method for MNSTATUS.
    URV peekMnstatus() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MNSTATUS));
      return csr.read();
    }

    /// Fast peek method for MIDELEG
    URV peekMideleg() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::MIDELEG));
      return csr.read();
    }

    /// Fast peek method for HIDELEG
    URV peekHideleg() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::HIDELEG));
      return csr.read();
    }

    URV peekDcsr() const
    {
      const auto& csr = regs_.at(size_t(CsrNumber::DCSR));
      return csr.read();
    }

    /// Set the current integer-register/CSR width.
    void turnOn32BitMode(bool flag)
    {
      rv32_ = flag;
    }

    /// Return the byte of the PMPCFG register associated with the
    /// given PMPADDR register. Return 0 if given PMPADDR register is
    /// out of bounds or is not implemented or if corresponding PMPCFG
    /// is not implemented.
    unsigned getPmpConfigByteFromPmpAddr(CsrNumber csrn) const;

    /// Record given CSR number as a being written by the current
    /// instruction. Recorded numbers can be later retrieved by the
    /// getLastWrittenRegs method.
    void recordWrite(CsrNumber num);

    void enableRecordWrite(bool flag)
    { recordWrite_ = flag; }

    /// Clear the remembered indices of the CSR register(s) written by
    /// the last instruction.
    void clearLastWrittenRegs()
    {
      for (auto& csrn : lastWrittenRegs_)
        {
          using CN = CsrNumber;
          regs_.at(size_t(csrn)).clearLastWritten();
          if (csrn == CN::FCSR or csrn == CN::FRM or csrn == CN::FFLAGS)
            {
              regs_.at(size_t(CN::FCSR)).clearLastWritten();
              regs_.at(size_t(CN::FRM)).clearLastWritten();
              regs_.at(size_t(CN::FFLAGS)).clearLastWritten();
            }
        }
          
      lastWrittenRegs_.clear();
      triggers_.clearLastWrittenTriggers();
    }

    /// Configure given trigger with given reset values, write and
    /// poke masks. Return true on success and false on failure.
    bool configTrigger(unsigned trigger,
                       const std::vector<uint64_t>& resets,
		       const std::vector<uint64_t>& masks,
		       const std::vector<uint64_t>& pokeMasks)
    { return triggers_.config(trigger, resets, masks, pokeMasks); }

    /// Tie CSR values of machine mode performance counters to the
    /// elements of the given vector so that when a counter in the
    /// vector is changed the corresponding CSR value changes and
    /// vice versa. This is done to avoid the overhead of CSR checking
    /// when incrementing performance counters.
    void tiePerfCounters(std::vector<uint64_t>& counters);

    /// Set the maximum performance counter event id. Ids larger than
    /// the max value are legalized to zero.
    void setMaxEventId(uint64_t maxId)
    { maxEventId_ = maxId; }

    /// Configure valid event. If this is used then events outside the
    /// given vector are replaced by zero before being assigned to an
    /// MHPMEVENT register. Otherwise, events greater that
    /// max-event-id are clamped to max-event-id before being assigned
    /// to an MHPMEVENT register.
    void configPerfEvents(std::vector<unsigned>& eventVec)
    {
      hasPerfEventSet_ = true;
      perfEventSet_.insert(eventVec.begin(), eventVec.end());
    }

    /// Lock/unlock mdseac. This supports imprecise load/store exceptions.
    void lockMdseac(bool flag)
    { mdseacLocked_ = flag; }

    /// Return true if MDSEAC register is locked (it is unlocked on reset
    /// and after a write to MDEAU).
    bool mdseacLocked() const
    { return mdseacLocked_; }

    /// Adjust the value of the PMPADDR register according to the grain mask and the A
    /// field of the corresponding PMPCFG. Return adjusted value. This is done on a CSR
    /// read since the read value of PMPADDR may be different than its internal value.
    URV adjustPmpValue(CsrNumber csrn, URV value) const;

    /// Read value of SIP (MIP masked with MIDELEG). This may
    /// map to VSIP with AIA.
    bool readSip(URV& value) const;

    /// Read value of SIE (MIE masked with MIDELEG). This may
    /// map to VSIE with AIA.
    bool readSie(URV& value) const;

    /// Helper to read method.
    bool readVsip(URV& value) const;

    /// Helper to read method.
    bool readMvip(URV& value) const;

    /// Helper to write method.
    bool writeMvip(URV value);

    /// Helper to read method.
    bool readHip(URV& value) const;

    /// Called whenever MVIEN or MIDELEG change to make HIDELEG read-only-zero where
    /// bot MVIEN and MIDELEG are zero.
    void updateHidelegMasks();

    /// Make MHPMEVENT.VSINH/VUINH (MHPMEVENTH in RV32) read-only zero when the
    /// hypervisor is disabled, and restore their masks when it is re-enabled.
    void updateMhpmeventHyperInhMasks(bool flag);

    /// Adjust the value of TIME/TIMEH by adding the time delta in
    /// virtual mode.
    URV adjustTimeValue(CsrNumber csrn, URV value, bool virtMode) const;

    /// Adjust the value of SSTATEEN by masking with MSTATEEN and HSTATEEN.
    URV adjustSstateenValue(CsrNumber csrn, URV value, bool virtMode) const;

    /// Adjust the value of HSTATEEN by masking with MSTATEEN.
    URV adjustHstateenValue(CsrNumber csrn, URV value) const;

    // Adjust the value of SCOUNTOVF by masking with MCOUNTEREN/HCOUNTEREN
    URV adjustScountovfValue(URV value, bool virtMode) const;

    bool readSeed(CsrNumber num, URV& value) const;

    /// Helpers to read method. The value of MISLECT is passed in index.
    bool readMireg (URV index, URV& value, bool virtMode) const;
    bool readMireg2(URV index, URV& value, bool virtMode) const;
    bool readMireg3(URV index, URV& value, bool virtMode) const;
    bool readMireg4(URV index, URV& value, bool virtMode) const;
    bool readMireg5(URV index, URV& value, bool virtMode) const;
    bool readMireg6(URV index, URV& value, bool virtMode) const;

    /// Helpers to read method. The value of MISLECT is passed in index.
    bool readSireg (URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg2(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg3(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg4(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg5(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg6(URV index, URV& value, PrivilegeMode, bool virtMode) const;

    /// Helpers to read method. The value of MISLECT is passed in index.
    bool readVsireg (URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg2(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg3(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg4(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg5(URV index, URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg6(URV index, URV& value, PrivilegeMode, bool virtMode) const;

    /// Helpers to read method.
    bool readMireg (URV& value, bool virtMode) const;
    bool readMireg2(URV& value, bool virtMode) const;
    bool readMireg3(URV& value, bool virtMode) const;
    bool readMireg4(URV& value, bool virtMode) const;
    bool readMireg5(URV& value, bool virtMode) const;
    bool readMireg6(URV& value, bool virtMode) const;

    /// Helpers to read method.
    bool readSireg (URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg2(URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg3(URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg4(URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg5(URV& value, PrivilegeMode, bool virtMode) const;
    bool readSireg6(URV& value, PrivilegeMode, bool virtMode) const;

    /// Helpers to read method.
    bool readVsireg (URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg2(URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg3(URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg4(URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg5(URV& value, PrivilegeMode, bool virtMode) const;
    bool readVsireg6(URV& value, PrivilegeMode, bool virtMode) const;

    /// Helper to write method: Mask with MIP/MIDELEG.
    bool writeSip(URV value, bool recordWr = true);

    /// Helper to write method: Mask with SIP/MIDELEG.
    bool writeSie(URV value, bool recordWr = true);

    /// Helper to write method.
    bool writeVsip(URV value);

    /// Helper to write method.
    bool writeVsie(URV value);

    /// Helper to write method: Mask with MSTATEEN/HSTATEEN.
    bool writeSstateen(CsrNumber num, URV value, bool recordWr = true);

    /// Helper to write method: Mask with MSTATEEN.
    bool writeHstateen(CsrNumber num, URV value, bool recordWr = true);

    /// Helpers to write method.
    bool writeMireg (CsrNumber num, URV value, bool recordWr = true);
    bool writeMireg2(CsrNumber num, URV value, bool recordWr = true);
    bool writeMireg3(CsrNumber num, URV value, bool recordWr = true);
    bool writeMireg4(CsrNumber num, URV value, bool recordWr = true);
    bool writeMireg5(CsrNumber num, URV value, bool recordWr = true);
    bool writeMireg6(CsrNumber num, URV value, bool recordWr = true);

    /// Helpers to write method.
    bool writeSireg (CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeSireg2(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeSireg3(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeSireg4(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeSireg5(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeSireg6(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);

    /// Helper to write method.
    bool writeVsireg (CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeVsireg2(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeVsireg3(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeVsireg4(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeVsireg5(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);
    bool writeVsireg6(CsrNumber num, PrivilegeMode pm, bool virt, URV value, bool recordWr = true);

    /// Translate a raw SISELECT/VSISELECT value in [0x200, 0x2FF] into the physical index
    /// of ctrEntries_ it currently names (spec: Y = (WRPTR - X - 1) % depth, X = sel - 0x200).
    /// Returns false (leaving phys unset) if X >= the current CTR depth, in which case the
    /// logical entry does not exist and callers must treat the access as read-only-0.
    bool ctrEntryPhysIndex(uint64_t sel, unsigned& phys) const;

    /// Helpers wiring sireg/vsireg (ctrsource), sireg2/vsireg2 (ctrtarget), and
    /// sireg3/vsireg3 (ctrdata) to the CTR entry-register logical-index mechanism (Sscsrind
    /// range 0x200-0x2FF). See iss-csr-guide's "Indirect CSR access" section.
    bool readCtrSource(uint64_t sel, URV& value) const;
    bool writeCtrSource(uint64_t sel, URV value);
    bool readCtrTarget(uint64_t sel, URV& value) const;
    bool writeCtrTarget(uint64_t sel, URV value);
    bool readCtrData(uint64_t sel, URV& value) const;
    bool writeCtrData(uint64_t sel, URV value);

    /// Encode a raw CtrCycleCounter value into ctrdata's 16-bit CC field (CCE in bits
    /// 15:12, CCM in bits 11:0), per smctr.adoc L636-L649/L654-L672/L683. This build
    /// implements a 3-bit CCE (values 0-7, requiring a 19-bit-significant counter per
    /// the Cycle Counter Size Options table), saturating to CCE=7/CCM=0xFFF once the
    /// counter exceeds what a 3-bit CCE can represent (smctr.adoc L683: "The CC value
    /// saturates when all implemented bits in CCM and CCE are 1").
    uint16_t encodeCtrCycleCount(uint64_t counter) const;

    /// Helper to write method.
    bool writeMseccfg(CsrNumber num, URV value, bool recordWr = true);

    /// Helper to write method.
    bool writeMtopei(bool record = false);

    /// Helper to write method.
    bool writeStopei(bool record = false);

    /// Helper to write method.
    bool writeVstopei(bool record = false);

    /// Helper to read method.
    bool readMtopei();

    /// Legalize an SRMCFG value. Return legalized value.
    URV legalizeSrmcfg(Csr<URV>* csr, URV current, URV value) const;

    /// Legalize a MENVCFG/SENVCFG/HENVCFG value. Return legalized value.
    URV legalizeEnvcfg(URV current, URV value) const;

    /// Legalize the DCSR value that writing next under mask over prev leaves. V is 0
    /// without the H extension. PRV and V together name a mode (debug spec, privilege
    /// mode encoding table): V=1 only with PRV=S (VS) or PRV=U (VU). An unsupported mode
    /// follows the policy of legalizePrivilegeMode. Return legalized value.
    URV legalizeDcsr(URV prev, URV next, URV mask) const;

    /// Legalize the stored DCSR value against the privilege modes and the H extension
    /// now enabled.
    void relegalizeDcsr();

    /// Legalize an SCTRDEPTH value: reject a reserved DEPTH encoding (0b101/0b110/0b111) and
    /// keep the current DEPTH field in that case. Return legalized value.
    URV legalizeSctrdepth(URV current, URV value) const;

    /// Legalize an SCTRSTATUS value: mask the WRPTR field (bits 7:0) down to ctrWrptrMask()
    /// so bits above the current CTR depth's live range read back as 0. Return legalized value.
    URV legalizeSctrstatus(URV current, URV value) const;

    /// Update scountovf, matching OF bit of given mhpmevent CSR.
    void updateScountovfValue(CsrNumber mhpmevent);

    /// Return true if given CSR number is a PMPADDR register and if
    /// that register is locked.  Return false otherwise.
    bool isPmpaddrLocked(CsrNumber csrn) const;

    /// Set the max number of guest interrupt count. This must be done before
    /// setDefaultMasks (configIsa) which derives the HGEIE/HGEIP masks from it.
    void setGuestInterruptCount(unsigned value)
    { geilen_ = value; }

    /// Return the guest interrupt count (GEILEN).
    unsigned guestInterruptCount() const
    { return geilen_; }

    /// Enable/disable user mode. This also makes MCOUNTEREN and MENVCFG/MENVCFGH
    /// implemented/not-implemented.
    void enableUserMode(bool flag);

    /// Enable/disable supervisor time compare.
    void enableSstc(bool flag)
    {
      sstcEnabled_ = flag;
      enableMenvcfgStce(flag);
      updateSstc();
    }

    /// Enable/disable svpbmt.
    void enableSvpbmt(bool flag)
    { enableMenvcfgPbmte(flag); }

    /// Enable/disable svadu
    void enableSvadu(bool flag)
    { enableMenvcfgAdue(flag); }

    /// Enable/disable smcdeleg.
    void enableSmcdeleg(bool flag)
    {
      smcdelegOn_ = flag;
      enableMenvcfgCde(flag);
      auto csr = findCsr(CsrNumber::SCOUNTINHIBIT);
      if (csr)
        csr->setImplemented(flag);
      updateSmcdeleg();
    }

    /// Enable/disable sscsrind (indirect CSR access).
    void enableSscsrind(bool flag)
    {
      sscsrindOn_ = flag;
      using enum CsrNumber;
      for (auto csrn : { SISELECT, SIREG, SIREG2, SIREG3, SIREG4, SIREG5, SIREG6 })
        {
          auto csr = findCsr(csrn);
          csr->setImplemented(flag);
        }

      bool hflag = hyperEnabled_ and flag;
      for (auto csrn : { VSISELECT, VSIREG, VSIREG2, VSIREG3, VSIREG4, VSIREG5, VSIREG6 })
        {
          auto csr = findCsr(csrn);
          csr->setImplemented(hflag);
        }
    }

    /// Enable/disable smcsrind (indirect CSR access).
    void enableSmcsrind(bool flag)
    {
      smcsrindOn_ = flag;
      using enum CsrNumber;
      for (auto csrn : { MISELECT, MIREG, MIREG2, MIREG3, MIREG4, MIREG5, MIREG6 })
        {
          auto csr = findCsr(csrn);
          csr->setImplemented(flag);
        }
    }

    /// Enable/disable Smctr (machine-level Control Transfer Records).
    void enableSmctr(bool flag);

    /// Enable/disable Ssctr (supervisor-level Control Transfer Records).
    void enableSsctr(bool flag);

    /// Recompute the implemented_ flag of sctrctl/sctrdepth/sctrstatus/vsctrctl from the
    /// current smctrOn_/ssctrOn_/hyperEnabled_. Called from both enableSmctr and
    /// enableSsctr: smctr.adoc L17 ("the machine-level extension, Smctr, encompasses all
    /// newly added CSRs ... for a hart across all privilege levels") makes Smctr alone
    /// sufficient to implement the S/VS-level CTR CSRs, and L17's Ssctr clause ("essentially
    /// identical to Smctr, except that it excludes machine-level CSRs") makes Ssctr alone
    /// independently sufficient too -- so either extension enables sctrctl/sctrdepth/
    /// sctrstatus/vsctrctl; only mctrctl stays Smctr-exclusive.
    void updateCtrImplemented();

    /// Zero every physical CTR entry register (all 256, regardless of current DEPTH) and the
    /// cycle counter. Used by SCTRCLR (Hart::execSctrclr, ctr.cpp).
    void clearCtrEntries();

    /// Reset CtrCycleCounter and CCV to 0 (spec L652/L685b). Called on any xctrctl write (via
    /// Hart::postCsrUpdate) and by SCTRCLR (Hart::execSctrclr, ctr.cpp).
    void resetCtrCycleCounter();

    /// Advance CtrCycleCounter by one cycle (spec L638: increments at the same rate as
    /// mcycle). The "is CTR active" qualification (current privilege mode enabled for
    /// recording, not frozen, not in Debug Mode) is the caller's (Hart's) responsibility,
    /// since CsRegs has no notion of privilege mode; this method unconditionally bumps
    /// the counter whenever called.
    void incrementCtrCycleCounter() { ++ctrCycleCounter_; }

    /// Recompute ctrDepth_ from the live SCTRDEPTH.DEPTH field, then re-mask
    /// SCTRSTATUS.WRPTR into a legal value for the new depth (spec L250: "On depth
    /// changes, WRPTR holds an unspecified but legal value"). Called from
    /// Hart::postCsrUpdate whenever SCTRDEPTH is written.
    void updateCtrDepth();

    /// Return the live WRPTR bitmask for the current ctrDepth_ (depth is always a power of two).
    unsigned ctrWrptrMask() const;

    /// Increment SCTRSTATUS.WRPTR by one, wrapping to 0 at ctrDepth_-1 (spec L250b).
    void incrementCtrWrptr();

    /// Decrement SCTRSTATUS.WRPTR by one, wrapping to ctrDepth_-1 at 0 (spec L250c). Used
    /// only by RAS-emulation's return-pop path (ctrPopReturn, called from
    /// Hart::maybeRecordCtrTransfer's RASEMU branch).
    void decrementCtrWrptr();

    /// Set (flag=true) or clear (flag=false) sctrstatus.FROZEN (bit 31), preserving
    /// WRPTR (bits 7:0) and all other bits unchanged (spec L251/L728). This is a
    /// hardware-driven state change (set by Hart::initiateTrap on a qualifying LCOFI/
    /// breakpoint trap, per smctr.adoc L720-L752), so it commits via poke(), the same
    /// mechanism incrementCtrWrptr()/decrementCtrWrptr() use for their own
    /// hardware-driven SCTRSTATUS changes, not the ordinary software-write/legalization
    /// path.
    void setCtrFrozen(bool flag);

    /// Insert a new entry at the current write pointer and advance it (spec L13,
    /// L446/L446b). The plain FIFO-push path: writes physical index = the live
    /// SCTRSTATUS.WRPTR value (before incrementing -- spec L239: WRPTR names the entry
    /// to be written NEXT), then calls incrementCtrWrptr(). Used by the normal
    /// (non-RAS-emulation) recording path; CsRegs::ctrPopReturn()/ctrOverwriteEntry0()
    /// are the alternate RAS-emulation methods used instead when xctrctl.RASEMU=1 --
    /// this function is unconditionally the plain FIFO-push path. Cycle-count fields
    /// (ccv/cc) are populated from the live ctrCcv_/ctrCycleCounter_ state via
    /// encodeCtrCycleCount(), then ctrCycleCounter_/ctrCcv_ are reset to start the next
    /// inter-record interval (spec L652/L685) -- unless rasemuCall is true (default
    /// false), in which case ccv is forced to false regardless of ctrCcv_: smctr.adoc
    /// L720-723 notes that a RAS-emulation return popping a call entry would need to add
    /// that entry's CC back into CtrCycleCounter to keep the elapsed count meaningful,
    /// and explicitly sanctions the simpler alternative this build takes instead --
    /// recording CCV=0 for every call made while RASEMU=1 (Hart::recordCtrTransfer's
    /// rasemuCall parameter, set only by maybeRecordCtrTransfer's RAS-emulation
    /// call-push site).
    void ctrPushEntry(uint64_t source, uint64_t target, unsigned type, bool misp,
                       bool rasemuCall = false);

    /// RAS-emulation "return" handling (xctrctl.RASEMU=1, spec L692/L692b): pop the most
    /// recent call record by decrementing SCTRSTATUS.WRPTR (wrapping per
    /// decrementCtrWrptr()) then invalidating (ctrsource.V=0) the physical entry WRPTR now
    /// points at -- no new entry is pushed and WRPTR's own increment path is never called.
    /// Only the valid bit is cleared; source/target/type/ccv/cc are left as-is (unlike
    /// SCTRCLR, which zeroes everything).
    void ctrPopReturn();

    /// RAS-emulation "co-routine swap" handling (xctrctl.RASEMU=1, spec L693): overwrite
    /// logical entry 0's content in place -- same field population (including real
    /// cycle-count encoding) as a normal ctrPushEntry() -- but WITHOUT advancing WRPTR, so
    /// the net effect is a combined pop+push with zero WRPTR movement.
    void ctrOverwriteEntry0(uint64_t source, uint64_t target, unsigned type);

    /// Update implementation status of Sstc (supervisor timer)
    /// related CSRs.  This is called when Sstc related configuration
    /// changes.
    void updateSstc();

    /// Update privilege of Smcdeleg related CSRs.
    void updateSmcdeleg();

    /// Update implementation status of shadow stack pointer. This is
    /// called when ssp related configuration changes.
    void updateSsp();

    /// Enable/disable F extension.
    void enableRvf(bool flag);

    /// Enable/disable compressed instructions (C or Zca), which make IALIGN 16.
    void enableRvc(bool flag)
    {
      // Least sig bit reads zero if Zca. Least sig 2 bits read zero if not Zca.
      URV mask = ~URV(0) << (flag ? 1 : 2);  // 
      regs_.at(size_t(CsrNumber::MEPC)).setReadMask(mask);
      regs_.at(size_t(CsrNumber::SEPC)).setReadMask(mask);
      regs_.at(size_t(CsrNumber::MNEPC)).setReadMask(mask);
      regs_.at(size_t(CsrNumber::VSEPC)).setReadMask(mask);
    }

    /// Enable/disable Zicntr extension.
    void enableZicntr(bool flag);

    /// Enable/disable Zihpm extension.
    void enableZihpm(bool flag);

    /// Enable/disable counter-overflow extension (sscofpmf)
    void enableSscofpmf(bool flag);

    /// Enable/disable access to certain CSRs from non-machine mode.
    void enableSmstateen(bool flag);

    /// Make the bits of MSTATEEN0/HSTATEEN0 that control the state of other
    /// extensions writable if and only if that state is implemented.
    void updateStateenMasks();

    /// Enable/disable Ssqosid extension.
    void enableSsqosid(bool flag);

    /// Enable/disable resubale non maskable interrupt extension.
    void enableSmrnmi(bool flag);

    /// Enable/disable supervisor mode.
    void enableSupervisorMode(bool flag);

    /// Enable/disable hypervisor mode.
    void enableHypervisorMode(bool flag);

    /// Enable/disable Smdbltrp (double-trap) extension. Updates mstatus write
    /// mask to include the MDT bit (bit 42) and sets its reset value to 1.
    void enableSmdbltrp(bool flag);

    /// Enable/disable Ssdbltrp (S-mode double-trap) extension. Makes MENVCFG.DTE
    /// writable, then gates SDT on the current MENVCFG.DTE and re-derives MTVAL2.
    void enableSsdbltrp(bool flag);

    /// If flag is false, HENVCFG.DTE and the SDT bit of MSTATUS/SSTATUS become
    /// read-only-zero; otherwise, they are readable and writable. Called with the
    /// current value of MENVCFG.DTE.
    void enableSdt(bool flag);

    /// Make VSSTATUS.SDT writable if Ssdbltrp and H are enabled and HENVCFG.DTE is set;
    /// otherwise, make it read-only-zero.
    void updateVsstatusSdt();

    /// Make MTVAL2 implemented if H is enabled or MENVCFG.DTE is set; otherwise,
    /// make it unimplemented.
    void updateMtval2();

    /// Enable/disable vector extension.
    void enableVector(bool flag);

    /// Enable/disable advanced interrupt architecture extension.
    void enableAia(bool flag);

    /// Enable/disable smmpm extension. Sets mseccfg.PMM
    /// to read-only zero if false.
    void enableSmmpm(bool flag);

    /// Enable/disable ssnpm extension. Sets senvcfg.PMM/henvcfg.PMM
    /// to read-only zero if false.
    void enableSsnpm(bool flag);

    /// Enable/disable smnpm extension. Sets menvcfg.PMM to
    /// read-only zero if false.
    void enableSmnpm(bool flag);

    /// Enable/disable zkr extension. Sets mseccfg.sseed/useed fields to read-only zero if
    /// false.
    void enableZkr(bool flag);

    /// Enable/disable the Smepmp (extended physical memory protection) extension. Sets
    /// mseccfg.mml/mmwp/rlb fields to read-only zero if false.
    void enableSmepmp(bool flag);

    /// Enable/disable zicfilp extension. Sets mseccfg/menvcfg/henvcfg/senvcfg.LPE
    /// to read-only zero if false.
    void enableZicfilp(bool flag);

    /// Make MSECCFG/MSECCFGH implemented if an extension that adds a field to MSECCFG
    /// (Smepmp, Zkr, Zicfilp, Smmpm) is enabled and not-implemented otherwise.
    void updateMseccfg();

    /// Enable/disable zicfiss extension. Sets menvcfg/henvcfg/senvcfg.SSE
    /// to read-only zero if false.
    void enableZicfiss(bool flag);

    /// Enable/disable smnip extension (nested machine interrupt preemption).
    void enableSmnip(bool flag);

    /// Enable/disable ssnip extension (nested supervisor interrupt preemption).
    void enableSsnip(bool flag);

    /// Enable/disable smcsps extension.
    void enableSmcsps(bool flag);

    /// Enable/disable sscsps extension.
    void enableSscsps(bool flag);

    /// Enable/disable smijt extension (jump-table CSR: mijt).
    void enableSmijt(bool flag);

    /// Enable/disable ssijt extension (jump-table CSR: sijt).
    void enableSsijt(bool flag);

    /// Return true if Smcdeleg extension is enabled.
    bool smcdelegOn() const
    { return smcdelegOn_; }

    /// Enable/disable the Smcntrpmf extension: privilege mode filtering for the
    /// MINSTRET/MCYCLE CSRs.
    void enableSmcntrpmf(bool flag)
    {
      smcntrpmfOn_ = flag;

      using enum CsrNumber;
      for (auto num : { MCYCLECFG, MINSTRETCFG })
        {
          auto csr = findCsr(num);
          if (csr)
            csr->setImplemented(flag);
        }

      if (rv32_)
        for (auto num : { MCYCLECFGH, MINSTRETCFGH })
          {
            auto csr = findCsr(num);
            if (csr)
              csr->setImplemented(flag);
          }

      URV inhMask = 0;
      if (flag)
        {
          if constexpr (sizeof(URV) == 8)
            {
              inhMask = URV(1) << 62;
              if (superEnabled_)
                inhMask |= URV(1) << 61;
              if (userEnabled_)
                inhMask |= URV(1) << 60;
              if (hyperEnabled_ and superEnabled_)
                inhMask |= URV(1) << 59;
              if (hyperEnabled_ and userEnabled_)
                inhMask |= URV(1) << 58;
            }
          else
            {
              inhMask = URV(1) << 30;
              if (superEnabled_)
                inhMask |= URV(1) << 29;
              if (userEnabled_)
                inhMask |= URV(1) << 28;
              if (hyperEnabled_ and superEnabled_)
                inhMask |= URV(1) << 27;
              if (hyperEnabled_ and userEnabled_)
                inhMask |= URV(1) << 26;
            }
        }

      if (not rv32_)
        for (auto num : { MCYCLECFG, MINSTRETCFG })
          {
            auto csr = findCsr(num);
            if (csr)
              {
                csr->setWriteMask(inhMask);
                csr->setPokeMask(inhMask);
              }
          }
      else
        for (auto num : { MCYCLECFGH, MINSTRETCFGH })
          {
            auto csr = findCsr(num);
            if (csr)
              {
                csr->setWriteMask(inhMask);
                csr->setPokeMask(inhMask);
              }
          }
    }

    /// Enable/disable virtual supervisor. When enabled, the trap-related
    /// CSRs point to their virtual counterparts (e.g. reading writing sstatus will
    /// actually read/write vsstatus).
    void enableVirtualSupervisor(bool flag);

    /// Return a legal mstatus value (changing mpp if necessary).
    URV legalizeMstatus(URV value) const;

    /// WARL-legalize MPP/MNPP. If requested is implemented, return it. If not:
    /// map to the least-privileged implemented mode when
    /// mapIllegalPrivilegeToLowest_ is set; otherwise keep previous if it is
    /// still legal, else fall back to the least-privileged implemented mode.
    PrivilegeMode legalizePrivilegeMode(PrivilegeMode requested,
                                        PrivilegeMode previous) const;

    /// Return true if the hart implements privilege mode pm.
    bool isPrivilegeModeSupported(PrivilegeMode pm) const;

    /// Return the least-privileged implemented mode.
    PrivilegeMode lowestPrivilegeMode() const;

    /// Called after an MHPMEVENT CSR is written/poked to update the
    /// contorl of the underlying counter.
    void updateCounterControl(CsrNumber number);

    /// Called after an MHPMEVENT CSR is written to update the control of the
    /// underlying counter and SCOUNTOVF.
    void mhpmeventWritten(CsrNumber number);

    /// Helpers to the readSireg* and writeSireg* methods for an SISELECT value sel
    /// owned by Smcdeleg (see isCounterDelegSelect). Return false if the access
    /// raises an illegal-instruction exception.
    bool readCounterDeleg(CsrNumber num, URV sel, URV& value) const;
    bool writeCounterDeleg(CsrNumber num, URV sel, URV value, bool recordWr);

    /// Set target to counterDelegTarget(num, sel) and return true if an access to
    /// it through Smcdeleg is legal.
    bool counterDelegAccess(CsrNumber num, URV sel, CsrNumber& target) const;

    /// Return the mask of the MINH bit of the given counter-state CSR if that bit is
    /// read-only zero through Smcdeleg, or 0.
    URV counterDelegMinhMask(CsrNumber target) const;

    /// Turn on/off virtual mode. When virtual mode is on read/write to
    /// supervisor CSRs get redirected to virtual supervisor CSRs and read/write
    /// of virtual supervisor CSRs become illegal.
    void setVirtualMode(bool flag)
    { virtMode_ = flag; updateSsp(); }

    /// helper to add fields of machine CSRs
    void addMachineFields();

    /// helper to add fields of supervisor CSRs
    void addSupervisorFields();

    /// helper to add fields of user CSRs
    void addUserFields();

    /// helper to add fields of vector CSRs
    void addVectorFields();

    /// helper to add fields of fp CSRs
    void addFpFields();

    /// helper to add fields of hypervisor CSRs
    void addHypervisorFields();

    /// helper to add fields of AIA CSRs
    void addAiaFields();

    /// helper to add fields of debug CSRs
    void addDebugFields();

    /// Return true if given CSR is a hypervisor CSR.
    bool isHypervisor(CsrNumber csrn) const
    {
      auto ix = size_t(csrn);
      if (ix < regs_.size())
        return regs_.at(ix).isHypervisor();
      return false;
    }

    /// Return true if given CSR is an AIA CSR.
    bool isAia(CsrNumber csrn) const
    {
      auto ix = size_t(csrn);
      if (ix < regs_.size())
        return regs_.at(ix).isAia();
      return false;
    }

    /// If flag is false, bit HENVCFG.STCE becomes read-only-zero;
    /// otherwise, bit is readable.
    void enableHenvcfgStce(bool flag);

    /// If flag is false, bit MENVCFG.STCE becomes read-only-zero;
    /// otherwise, bit is readable.
    void enableMenvcfgStce(bool flag);

    /// Return the value of the STCE bit of the MENVCFG CSR. Return false if CSR is not
    /// implemented or if SSTC extension is off.
    bool menvcfgStce()
    {
      if (not sstcEnabled_)
	return false;

      // Read MENVCFG in RV64 and MENCCFGH:MENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::MENVCFG, value))
        return false;

      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.STCE;
    }

    /// Return the MTE bit of the TCONTROL CSR. Return false if CSR is not implemented.
    bool tcontrolMte()
    {
      auto csr = getImplementedCsr(CsrNumber::TCONTROL);
      if (not csr)
	return false;
      TcontrolFields<URV> tcf{csr->read()};
      return tcf.bits_.mte_;
    }      

    /// Save TCONTROL.MTE into TCONTROL.MPTE. This is called on traps to machine mode.
    void saveTcontrolMte()
    {
      if (not triggers_.isTcontrolEnabled())
        return;
      auto csr = getImplementedCsr(CsrNumber::TCONTROL);
      if (not csr)
	return;
      TcontrolFields<URV> tcf{csr->read()};
      tcf.bits_.mpte_ = tcf.bits_.mte_;
      tcf.bits_.mte_ = 0;
      csr->poke(tcf.value_);
      triggers_.enableMachineMode(tcontrolMte());
      recordWrite(CsrNumber::TCONTROL);
    }

    /// Restore TCONTROL.MTE from TCONTROL.MPTE. This is called by mret.
    void restoreTcontrolMte()
    {
      if (not triggers_.isTcontrolEnabled())
        return;
      auto csr = getImplementedCsr(CsrNumber::TCONTROL);
      if (not csr)
	return;
      TcontrolFields<URV> tcf{csr->read()};
      tcf.bits_.mte_ = tcf.bits_.mpte_;
      csr->poke(tcf.value_);
      triggers_.enableMachineMode(tcontrolMte());
      recordWrite(CsrNumber::TCONTROL);
    }

    /// If flag is false, bit HENVCFG.PBMTE becomes read-only-zero; otherwise, bit is
    /// readable.
    void enableHenvcfgPbmte(bool flag);

    /// If flag is false, bit MENVCFG.PBMTE becomes read-only-zero; otherwise, bit is
    /// readable.
    void enableMenvcfgPbmte(bool flag);

    /// If flag is false, bit HENVCFG.ADUE becomes read-only-zero; otherwise, bit is
    /// readable.
    void enableHenvcfgAdue(bool flag);

    /// If flag is false, bit MENVCFG.ADUE becomes read-only-zero; otherwise, bit is
    /// readable.
    void enableMenvcfgAdue(bool flag);

    /// If flag is false, bit MENVCFG.CDE becomes read-only-zero; otherwise, bit is
    /// readable.
    void enableMenvcfgCde(bool flag);

    /// If flag is false, bit MENVCFG.DTE becomes read-only-zero; otherwise, bit is
    /// readable and writable. Depends only on the Ssdbltrp extension, not on the
    /// current value of DTE.
    void enableMenvcfgDte(bool flag);

    /// Return the value of the PBMTE bit of the MENVCFG CSR. Return
    /// false if CSR is not implemented.
    bool menvcfgPbmte()
    {
      // Read MENVCFG in RV64 and MENCCFGH:MENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::MENVCFG, value))
        return false;

      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.PBMTE;
    }

    /// Return the value of the STCE bit of the HENVCFG CSR. Return
    /// false if CSR is not implemented
    bool henvcfgStce() const
    {
      // Read HENVCFG in RV64 and HENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::HENVCFG, value))
        return false;

      HenvcfgFields<uint64_t> fields(value);
      return fields.bits_.STCE;
    }

    /// Return the value of the PBMTE bit of the HENVCFG CSR. Return
    /// false if CSR is not implemented.
    bool henvcfgPbmte()
    {
      // Read HENVCFG in RV64 and HENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::HENVCFG, value))
        return false;

      HenvcfgFields<uint64_t> fields(value);
      return fields.bits_.PBMTE;
    }

    /// Return the ADUE bit of MENVCFG CSR.
    bool menvcfgAdue()
    {
      // Read MENVCFG in RV64 and MENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::MENVCFG, value))
        return false;

      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.ADUE;
    }

    /// Return the ADUE bit of HENVCFG CSR.
    bool henvcfgAdue()
    {
      // Read HENVCFG in RV64 and HENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::HENVCFG, value))
        return false;

      HenvcfgFields<uint64_t> fields(value);
      return fields.bits_.ADUE;
    }

    /// Return the CDE bit of MENVCFG CSR.
    bool menvcfgCde() const
    {
      // Read MENVCFG in RV64 and MENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::MENVCFG, value))
        return false;

      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.CDE;
    }

    /// Return the DTE bit of MENVCFG CSR.  Double trap enable.
    bool menvcfgDte()
    {
      // Read MENVCFG in RV64 and MENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::MENVCFG, value))
        return false;

      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.DTE;
    }

    /// Return the PMM bits of MSECCFG CSR. Returns 0
    /// if not implemented.
    uint8_t mseccfgPmm()
    {
      if constexpr (sizeof(URV) == 4)
        return 0;
      else
        {
          auto csr = getImplementedCsr(CsrNumber::MSECCFG);
          if (not csr)
            return 0;
          URV value = csr->read();
          MseccfgFields<uint64_t> fields(value);
          return fields.bits_.PMM;
        }
    }

    /// Return the PMM bits of MENVCFG CSR. Returns 0
    /// if not implemented.
    uint8_t menvcfgPmm()
    {
      // Read MENVCFG in RV64 and MENCCFGH:MENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::MENVCFG, value))
        return false;

      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.PMM;
    }

    /// Return the PMM bits of SENVCFG CSR. Returns 0
    /// if not implemented.
    uint8_t senvcfgPmm()
    {
      if (rv32_)
        return 0;

      auto csr = getImplementedCsr(CsrNumber::SENVCFG);
      if (not csr)
	return 0;
      URV value = csr->read();
      SenvcfgFields<uint64_t> fields(value);
      return fields.bits_.PMM;
    }

    /// Return the PMM bits of HENVCFG CSR. Returns 0
    /// if not implemented.
    uint8_t henvcfgPmm()
    {
      // Read HENVCFG in RV64 and HENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::HENVCFG, value))
        return false;

      HenvcfgFields<uint64_t> fields(value);
      return fields.bits_.PMM;
    }

    /// Return the LPE bits of MSECCFG CSR. Returns 0
    /// if not implemented.
    uint8_t mseccfgMlpe()
    {
      auto csr = getImplementedCsr(CsrNumber::MSECCFG);
      if (not csr)
        return 0;
      URV value = csr->read();
      MseccfgFields<uint64_t> fields(value);
      return fields.bits_.MLPE;
    }

    /// Return the LPE bits of MENVCFG CSR. Returns 0
    /// if not implemented.
    uint8_t menvcfgLpe()
    {
      auto csr = getImplementedCsr(CsrNumber::MENVCFG);
      if (not csr)
        return 0;
      URV value = csr->read();
      MenvcfgFields<URV> fields(value);
      return fields.bits_.LPE;
    }

    /// Return the LPE bits of SENVCFG CSR. Returns 0
    /// if not implemented.
    uint8_t senvcfgLpe()
    {
      auto csr = getImplementedCsr(CsrNumber::SENVCFG);
      if (not csr)
        return 0;
      URV value = csr->read();
      SenvcfgFields<URV> fields(value);
      return fields.bits_.LPE;
    }

    /// Return the LPE bits of HENVCFG CSR. Returns 0
    /// if not implemented.
    uint8_t henvcfgLpe()
    {
      // Read HENVCFG in RV64 and HENCCFGH:HENCCFG in RV32.
      uint64_t value = 0;
      if (not read64(CsrNumber::HENVCFG, value))
        return 0;

      HenvcfgFields<uint64_t> fields(value);
      return fields.bits_.LPE;
    }

    /// Return the SSE bits of MENVCFG CSR. Returns 0
    /// if not implemented.
    bool menvcfgSse()
    {
      auto csr = getImplementedCsr(CsrNumber::MENVCFG);
      if (not csr)
        return false;
      URV value = csr->read();
      MenvcfgFields<uint64_t> fields(value);
      return fields.bits_.SSE;
    }

    /// Return the SSE bits of SENVCFG CSR. Returns 0
    /// if not implemented.
    bool senvcfgSse()
    {
      auto csr = getImplementedCsr(CsrNumber::SENVCFG);
      if (not csr)
        return false;
      URV value = csr->read();
      SenvcfgFields<uint64_t> fields(value);
      return fields.bits_.SSE;
    }

    /// Return the SSE bits of HENVCFG CSR. Returns 0
    /// if not implemented.
    bool henvcfgSse()
    {
      auto csr = getImplementedCsr(CsrNumber::HENVCFG);
      if (not csr)
        return false;
      URV value = csr->read();
      HenvcfgFields<uint64_t> fields(value);
      return fields.bits_.SSE;
    }

    /// Return the SSEED and USEED bits of the MSECCFG CSR.
    /// Returns false if not implemented.
    bool mseccfgSeed(bool& sseed, bool& useed) const
    {
      auto csr = getImplementedCsr(CsrNumber::MSECCFG);
      if (not csr)
        return false;
      URV value = csr->read();
      MseccfgFields<URV> fields(value);
      sseed = fields.bits_.SSEED;
      useed = fields.bits_.USEED;
      return true;
    }

    /// Set ix to the counter index corresponding to the given
    /// MHPMEVENT CSR number (0 for MHPMEVENT3, 1 for MHPMEVENT4, ...)
    /// Return true on success and false if number does not correspond
    /// to an MHPMEVENT CSR.
    bool getIndexOfMhpmevent(CsrNumber csrn, unsigned& ix) const
    {
      if (csrn >= CsrNumber::MHPMEVENT3 and csrn <= CsrNumber::MHPMEVENT31)
	{
	  ix = unsigned(csrn) - unsigned(CsrNumber::MHPMEVENT3);
	  return true;
	}

      if (rv32_)
	{
	  if (csrn >= CsrNumber::MHPMEVENT3H and csrn <= CsrNumber::MHPMEVENT31H)
	    {
	      ix = unsigned(csrn) - unsigned(CsrNumber::MHPMEVENT3H);
	      return true;
	    }
	}

      return false;
    }

    /// Set value to the value of the MHPMEVENT register indexed by
    /// the given index (0 corresponds to MHPMEVENT3).  For RV32 and
    /// if counter-overflow is enabled, then use the MHPMEVENTH
    /// registers to get the upper 64-bits of the returned value.
    /// Return true on success.  Return false leaving value unmodified
    /// if index is out of bounds.
    bool getMhpmeventValue(unsigned ix, uint64_t& value) const
    {
      if (ix >= 29)
	return false;
      
      using CN = CsrNumber;
      CN csrn = CN(unsigned(CN::MHPMEVENT3) + ix);
      auto csr = findCsr(csrn);
      if (not csr)
	return false;

      value = csr->read();

      if (rv32_ and cofEnabled_)
	  {
	    CN hcsrn = CN(unsigned(CN::MHPMEVENT3H) + ix);
	    auto hcsr = this->findCsr(hcsrn);
	    if (not hcsr)
	      return false;
	    value |= uint64_t(hcsr->read()) << 32;
	  }

      return true;
    }

    /// Returns true if CSR is defined as part of a STATEEN and enabled, or
    /// not part of STATEEN. Returns false otherwise. 
    bool isStateEnabled(CsrNumber num, PrivilegeMode mode, bool virtMode) const;

    /// Update the mask of the LCOF bit in MVIP/MVIEN based on extensions sscofpmf and
    /// smaia. Also update HVIP/HVIEN/VSIP/VSIE if hypervisor enabled.
    void updateLcofMask();

    /// Shift VS-interrupt bit positions to S-interrupt bit positions.
    static URV vsInterruptToS(URV bits)
    {
      using IC = InterruptCause;
      URV mask = ((URV(1) << unsigned(IC::VS_SOFTWARE))  |
                  (URV(1) << unsigned(IC::VS_TIMER))     |
                  (URV(1) << unsigned(IC::VS_EXTERNAL))) ;

      URV vs = bits & mask;
      bits &= ~mask;
      return bits | (vs >> 1);
    }

    /// Same as above but from S to VS.
    static URV sInterruptToVs(URV bits)
    {
      using IC = InterruptCause;
      URV mask = ((URV(1) << unsigned(IC::S_SOFTWARE))  |
                  (URV(1) << unsigned(IC::S_TIMER))     |
                  (URV(1) << unsigned(IC::S_EXTERNAL))) ;

      URV s = bits & mask;
      bits &= ~mask;
      return bits | (s << 1);
    }

    /// Determine the highest priority interrupt from among the nominal
    /// interrupt numbers.
    unsigned highestIidPrio(uint64_t bits, PrivilegeMode mode, bool virtMode) const;

    /// Determine if prio1 has higher priority than prio2 interrupt.
    bool higherIidPrio(uint32_t prio1, uint32_t prio2, PrivilegeMode mode, bool virtMode) const;

    /// Set interrupt priorities for the benefit of *topi registers. This is
    /// necessary to support custom/local interrupt definitions.
    void updateIidPrio(const std::vector<InterruptCause>& mInterrupts,
                       const std::vector<InterruptCause>& sInterrupts,
                       const std::vector<InterruptCause>& vsInterrupts)
    {
      mInterrupts_ = mInterrupts;
      sInterrupts_ = sInterrupts;
      vsInterrupts_ = vsInterrupts;
    }

    /// Modify read/write masks of VSIP/VSIE according to HVIEN/HIDELEG and
    /// the state of the Sscofpmf extension.
    void updateVsieVsipMasks();

    /// Return true if value virtual timer has expired: time + delta >= limit where time,
    /// delta, and limit are respectively the values of the TIME, HTIMEDELTA, and
    /// VSTIMECMP CSRs.
    bool virtTimerExpired() const;

    /// Called when a perfomrance register overflows. Updates the corresponding bit
    /// in the SCOUNTOVF CSR, and sets MIP.LCOF.  The given index is the relative
    /// index of the overflowing counter (MHPMEVENT3 has index 0).
    void perfCounterOverflowed(unsigned ix);

    /// Mark given CSR numbers as high/low peers. For example, MSTATUSH is the
    /// high peer of MSTATUS.  Valid in RV32.
    void markHighLowPair(CsrNumber high, CsrNumber low);

  private:

    // Change the default values of the poke (implemened bits) and write masks of the CSRs
    // based on the extensions in the isa string. Hart::configIsa calls this after the CSR
    // configurations of the user config file (e.g. whisper.json) are applied, so it overrides
    // them for the bits it sets.
    void setDefaultMasks(const Isa& isa);

    /// Tie mscontext to scontext, or untie it, according to mscontextOn_.
    void updateMscontext();

    /// Tie hcontext to mcontext.hcontext (debug spec 5.7.7).
    void updateHcontext();

    const PmpManager& pmpMgr_;
    const PmaManager& pmaMgr_;

    std::vector< Csr<URV> > regs_;
    std::unordered_map<std::string, CsrNumber, util::string_hash, std::equal_to<>> nameToNumber_;

    Triggers<URV> triggers_;
    std::shared_ptr<TT_IMSIC::Imsic> imsic_;
    std::shared_ptr<TT_ACLIC::Aclic> aclic_;

    // Register written since most recent clearLastWrittenRegs
    std::vector<CsrNumber> lastWrittenRegs_;

    // Counters implementing machine performance counters.
    PerfRegs mPerfRegs_;


    uint64_t maxEventId_ = ~uint64_t(0);  // Default unlimited.
    std::unordered_set<unsigned> perfEventSet_;

    URV shadowSie_ = 0;     // Used where mideleg is 0 and mvien is 1.

    unsigned geilen_ = 0;   // Guest interrupt count.

    bool rv32_ = sizeof(URV) == 4;  // True if in RV32 (false if in RV64).

    // Number of programmable event selectors: MHPMEVENT3 to MHPMEVENT31.
    static constexpr unsigned mhpmeventCount_ = 29;

    // VSINH/VUINH bits removed from the MHPMEVENT (MHPMEVENTH in RV32) write/poke/read
    // masks while the hypervisor is disabled; the stored field values are retained.
    std::array<URV, mhpmeventCount_> mhpmeventHyperInhWriteMask_{};
    std::array<URV, mhpmeventCount_> mhpmeventHyperInhPokeMask_{};
    std::array<URV, mhpmeventCount_> mhpmeventHyperInhReadMask_{};

    bool hasPerfEventSet_ = false;  // True if perf events defiend in perfEventSet_.

    bool mdseacLocked_ = false;   // Once written, MDSEAC persists until MDEAU is written.
    bool userEnabled_ = false;    // User mode enabled
    bool superEnabled_ = false;   // Supervisor
    bool mapIllegalPrivilegeToLowest_ = false;  // Legacy Whisper MPP/MNPP/DCSR.PRV/V WARL.
    bool hyperEnabled_ = false;   // Hypervisor
    bool sstcEnabled_ = false;    // Supervisor time compare
    bool cofEnabled_ = false;     // Counter overflow

    bool stateenOn_ = false;      // Mstateen extension.
    bool sdtrigOn_ = false;       // Stdtrig (debug triggers) extension.
    bool mscontextOn_ = false;    // mscontext alias of scontext (debug spec 5.7.10).
    bool ssqosidOn_ = false;      // Ssqosid extension.
    bool aiaEnabled_ = false;     // Aia extension.

    bool smcdelegOn_ = false;     // Smcdeleg extension (counter delegation).
    bool smcntrpmfOn_ = false;    // Smcntrpmf extension (cycle/instret cfg filtering).
    bool sscsrindOn_ = false;     // Sscsrind extension (indirect CSR).
    bool smcsrindOn_ = false;     // Smcsrind extension (indirect CSR).
    bool smctrOn_ = false;        // Smctr extension (Control Transfer Records, M-level).
    bool ssctrOn_ = false;        // Ssctr extension (Control Transfer Records, S-level).

    unsigned ctrDepth_ = 16;        // Current CTR buffer depth in entries (SCTRDEPTH.DEPTH decode).
    uint64_t ctrCycleCounter_ = 0;  // CtrCycleCounter: elapsed cycles since last CTR record.
    bool ctrCcv_ = false;           // Cycle-count-valid for the NEXT record to be made.

    /// One physical CTR buffer entry (ctrsource/ctrtarget/ctrdata triple, logically indexed
    /// by the Sscsrind entry-register interface -- see iss-csr-guide's "Indirect CSR access"
    /// section; routing of sireg*/vsireg* to these entries is wired via the
    /// isCtrEntrySelect(sel) checks in CsRegs::read/writeSireg*/Vsireg* (CsRegs.cpp)).
    struct CtrEntry
    {
      bool valid = false;
      uint64_t source = 0;
      uint64_t target = 0;
      bool misp = false;     // Always 0: MISP unimplemented in this build (deliberate scope cut).
      unsigned type = 0;
      bool ccv = false;
      uint16_t cc = 0;
    };
    std::array<CtrEntry, 256> ctrEntries_;
    bool zihpmOn_ = false;        // Zihpm extension (performance counters).
    bool zicntrOn_ = false;       // Zicntr extension (counters).
    bool smepmpOn_ = false;       // Smepmp extension (mseccfg.MML/MMWP/RLB).
    bool zkrOn_ = false;          // Zkr extension (mseccfg.USEED/SSEED).
    bool zicfilpOn_ = false;      // Zicfilp extension (mseccfg.MLPE).
    bool smmpmOn_ = false;        // Smmpm extension (mseccfg.PMM).
    bool smdbltrpOn_ = false;
    bool ssdbltrpOn_ = false;

    bool recordWrite_ = true;     // True if CSR writes should be recorded (for tracing).
    bool debugMode_ = false;      // True if in debug mode.
    bool virtMode_ = false;       // True if hart virtual (V) mode is on.
    bool seiPin_ = false;         // Value of software external interrupt pin.
    bool aplicSei_ = false;       // Supervisor external interrupt signal from the APLIC.
    bool aplicMei_ = false;       // Machine external interrupt signal from the APLIC.
    URV intGenPins_ = 0;          // MIP bits driven by the interrupt generator.

    bool nopIregOnOobIselect_ = false;  // Trap on unimplemented *iselect (spec recommended).
    std::function<uint64_t()> seedKeySource_;  // Seeds each SEED read; empty: host entropy.


    std::vector<InterruptCause> mInterrupts_;
    std::vector<InterruptCause> sInterrupts_;
    std::vector<InterruptCause> vsInterrupts_;

    std::vector<CsrNumber> customH_;   // Custom CSR marked as belonging to H extension.

    std::vector<uint64_t> pmacfgVals_;
    std::vector<uint64_t> pmamaskVals_;
  };
}
