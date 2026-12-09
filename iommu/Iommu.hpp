// Copyright 2024 Tenstorrent Corporation.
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

#include <string>
#include <optional>
#include <vector>
#include <cinttypes>
#include "virtual_memory/VirtMem.hpp"
#include "DeviceContext.hpp"
#include "ProcessContext.hpp"
#include "FaultQueue.hpp"
#include "Ats.hpp"
#include "PmpManager.hpp"
#include "PmaManager.hpp"

namespace TT_IOMMU
{
  using PrivilegeMode = WdRiscv::PrivilegeMode;
  using PmpManager = WdRiscv::PmpManager;
  using PmaManager = WdRiscv::PmaManager;
  using Pmp = WdRiscv::Pmp;
  using Pma = WdRiscv::Pma;
  using Tlb = WdRiscv::Tlb;
  using ExceptionCause = WdRiscv::ExceptionCause;
  using VirtMem = WdRiscv::VirtMem;

  // Performance monitoring event IDs (RISC-V IOMMU spec section 6.23)
  enum class HpmEventId : uint16_t
    {
      NoCount = 0,              // Do not count
      UntranslatedReq = 1,      // Untranslated requests
      TranslatedReq = 2,        // Translated requests
      AtsTransReq = 3,          // ATS Translation requests
      TlbMiss = 4,              // TLB miss (supports IDT)
      DdtWalk = 5,              // Device Directory Walks
      PdtWalk = 6,              // Process Directory Walks
      SvsPtWalk = 7,            // S/VS-stage Page Table Walks (supports IDT)
      GPtWalk = 8,              // G-stage Page Table Walks (supports IDT)
      // 9-16383 reserved for future standard use
    };

  enum class IgsMode : uint32_t
    {
      Msi, Wsi, Both, Reserved
    };

  union Capabilities {
    struct {
      uint64_t version        : 8;
      uint64_t sv32           : 1;
      uint64_t sv39           : 1;
      uint64_t sv48           : 1;
      uint64_t sv57           : 1;
      uint64_t reserved0      : 2;
      uint64_t svrsw60t59b    : 1;
      uint64_t svpbmt         : 1;
      uint64_t sv32x4         : 1;
      uint64_t sv39x4         : 1;
      uint64_t sv48x4         : 1;
      uint64_t sv57x4         : 1;
      uint64_t reserved1      : 1;
      uint64_t amo_mrif       : 1;
      uint64_t msi_flat       : 1;
      uint64_t msi_mrif       : 1;
      uint64_t amo_hwad       : 1;
      uint64_t ats            : 1;
      uint64_t t2gpa          : 1;
      uint64_t end            : 1;
      uint64_t igs            : 2;
      uint64_t hpm            : 1;
      uint64_t dbg            : 1;
      uint64_t pas            : 6;
      uint64_t pd8            : 1;
      uint64_t pd17           : 1;
      uint64_t pd20           : 1;
      uint64_t qosid          : 1;
      uint64_t nl             : 1;
      uint64_t s              : 1;
      uint64_t reserved2      : 12;
      uint64_t custom         : 8;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union Fctl {
    struct {
      uint32_t be         : 1;
      uint32_t wsi        : 1;
      uint32_t gxl        : 1;
      uint32_t reserved   : 13;
      uint32_t custom     : 16;
    } fields;
    uint32_t value;
  };

  union Ddtp {
    enum class Mode : uint32_t {
      Off = 0, Bare = 1, Level1 = 2, Level2 = 3, Level3 = 4
    };

    struct {
      Mode     iommu_mode : 4;
      uint64_t busy       : 1;
      uint64_t reserved0  : 5;
      uint64_t ppn        : 44;
      uint64_t reserved1  : 10;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;

    /// Return the number of levels encoded in this DDTP or 0 if no valid number of
    /// levels.
    unsigned levels() const
    {
      switch (fields.iommu_mode)
      {
      case Mode::Level1: return 1;
      case Mode::Level2: return 2;
      case Mode::Level3: return 3;
      default: return 0;
      }
      return 0;
    }
  };
  static_assert(sizeof(Ddtp) == 8, "Ddtp not 8 bytes in size");

  union Xqb {
    struct {
      uint64_t log2szm1   : 5  = 0;
      uint64_t reserved0  : 5  = 0;
      uint64_t ppn        : 44 = 0;
      uint64_t reserved1  : 10 = 0;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;

    uint64_t capacity() const {
        return 1ull << (fields.log2szm1+1);
    }
  };

  using Cqb = Xqb;
  using Fqb = Xqb;
  using Pqb = Xqb;

  union Cqcsr {
    struct {
      uint32_t cqen       : 1;
      uint32_t cie        : 1;
      uint32_t reserved0  : 6;
      uint32_t cqmf       : 1;
      uint32_t cmd_to     : 1;
      uint32_t cmd_ill    : 1;
      uint32_t fence_w_ip : 1;
      uint32_t reserved1  : 4;
      uint32_t cqon       : 1;
      uint32_t busy       : 1;
      uint32_t reserved2  : 10;
      uint32_t custom     : 4;
    } fields;
    uint32_t value;
  };

  union Fqcsr {
    struct {
      uint32_t fqen       : 1;
      uint32_t fie        : 1;
      uint32_t reserved0  : 6;
      uint32_t fqmf       : 1;
      uint32_t fqof       : 1;
      uint32_t reserved1  : 6;
      uint32_t fqon       : 1;
      uint32_t busy       : 1;
      uint32_t reserved2  : 10;
      uint32_t custom     : 4;
    } fields;
    uint32_t value;
  };

  union Pqcsr {
    struct {
      uint32_t pqen       : 1;
      uint32_t pie        : 1;
      uint32_t reserved0  : 6;
      uint32_t pqmf       : 1;
      uint32_t pqof       : 1;
      uint32_t reserved1  : 6;
      uint32_t pqon       : 1;
      uint32_t busy       : 1;
      uint32_t reserved2  : 10;
      uint32_t custom     : 4;
    } fields;
    uint32_t value;
  };

  union Ipsr {
    struct {
      uint32_t cip        : 1;
      uint32_t fip        : 1;
      uint32_t pmip       : 1;
      uint32_t pip        : 1;
      uint32_t reserved0  : 4;
      uint32_t custom     : 8;
      uint32_t reserved1  : 16;
    } fields;
    uint32_t value;
  };

  union Iocountovf {
    struct {
      uint32_t cy     : 1;
      uint32_t hpm    : 31;
    } fields;
    uint32_t value;
  };

  union Iocountinh {
    struct {
      uint32_t cy     : 1;
      uint32_t hpm    : 31;
    } fields;
    uint32_t value;
  };

  union Iohpmcycles {
    struct {
      uint64_t counter    : 63;
      uint64_t of         : 1;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union Iohpmevt {
    struct {
      uint64_t eventId    : 15;
      uint64_t dmask      : 1;
      uint64_t pid_pscid  : 20;
      uint64_t did_gscid  : 24;
      uint64_t pv_pscv    : 1;
      uint64_t dv_gscv    : 1;
      uint64_t idt        : 1;
      uint64_t of         : 1;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union TrReqIova {
    struct {
      uint64_t reserved   : 12;
      uint64_t vpn        : 52;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union TrReqCtl {
    struct {
      uint64_t go_busy    : 1;
      uint64_t priv       : 1;
      uint64_t exe        : 1;
      uint64_t nw         : 1;
      uint64_t reserved0  : 8;
      uint64_t pid        : 20;
      uint64_t pv         : 1;
      uint64_t reserved1  : 3;
      uint64_t custom     : 4;
      uint64_t did        : 24;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union TrResponse {
    struct {
      uint64_t fault      : 1;
      uint64_t reserved0  : 6;
      uint64_t pbmt       : 2;
      uint64_t s          : 1;
      uint64_t ppn        : 44;
      uint64_t reserved1  : 6;
      uint64_t custom     : 4;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union IommuQosid {
    struct {
      uint32_t rcid       : 12;
      uint32_t reserved0  : 4;
      uint32_t mcid       : 12;
      uint32_t reserved1  : 4;
    } fields;
    uint32_t value;
  };

  union Icvec {
    struct {
      uint64_t civ        : 4;
      uint64_t fiv        : 4;
      uint64_t pmiv       : 4;
      uint64_t piv        : 4;
      uint64_t reserved   : 16;
      uint64_t custom     : 32;
    } fields;
    std::array<uint32_t, 2> words;
    uint64_t value;
  };

  union MsiCfgTbl {
    struct {
      uint64_t msi_addr;
      uint32_t msi_data;
      uint32_t msi_vec_ctl;
    } regs;
    std::array<uint32_t, 4> words;
  };


  enum class InvalidationScope {
    GlobalDevice,      // G=1: All entries for this device
    ProcessSpecific,   // PV=1: Entries for specific PID
    AddressSpecific,   // address != 0: Specific page/range
    ProcessAndAddress  // PV=1 && address != 0: Process-specific address
  };

  union PageRequest {

    PageRequest(std::array<uint64_t, 2> value = {})
    : value_(value)
    { }

    std::array<uint64_t, 2> value_;

    struct {
      // value_[0]:
      uint64_t reserved0_ : 12;
      uint64_t pid_       : 20;
      uint64_t pv_        : 1;
      uint64_t priv_      : 1;
      uint64_t exec_      : 1;
      uint64_t reserved1_ : 5;
      uint64_t did_       : 24;
      // value_[1]:
      uint64_t r_         : 1;
      uint64_t w_         : 1;
      uint64_t l_         : 1;
      uint64_t prgi_      : 9;
      uint64_t address_   : 52;
    } bits_;
  };
  static_assert(sizeof(PageRequest) == 16, "PageRequest not 16 bytes in size");

  /// Iommu request: Translation request sent to the IOMMU from a device. Exactly one of
  /// read/write/exec must be true.
  struct IommuRequest
  {
    using PM = PrivilegeMode;

    unsigned devId = 0;       // Device id.
    bool hasProcId = false;   // True if request has a valid process id
    unsigned procId = 0;      // Process Id
    uint64_t iova = 0;        // IO virtual address.

    Ttype type = Ttype::None; // Inbound transaction type. Ttype defined in FaultQueue.hpp.
    PM privMode = PM::User;   // Privilege mode
    unsigned size = 0;        // Size of access in bytes
    bool isDebug = false;     // Request is from debug interface
    bool atsExec = false;     // True if ATS request is for execute permission.

    /// Return true if this is a translated request: iova is an SPA that is already
    /// translated and need no further translation. Return false if this an untranslated
    /// request (iova needs to be translated). Note that if dc.t2gpa is 1, the iova is a
    /// GPA that would be translated using stage2 translation even though this method
    /// returns true (in this case is-translated means is partially translated).
    bool isTranslated() const  // Translated request
    { return type == Ttype::TransRead or type == Ttype::TransWrite or type == Ttype::TransExec; }

    /// Return true if the request is for a read.
    bool isRead() const
    {
      if (isAtsExec())
        return false;
      return type == Ttype::TransRead or type == Ttype::UntransRead or type == Ttype::PcieAts;
    }

    /// Return true if the request is for a write.
    bool isWrite() const
    {
      if (isAtsExec())
        return false;
      return type == Ttype::TransWrite or type == Ttype::UntransWrite;
    }

    /// Return true if the request is for a read-for-exec.
    bool isExec() const
    {
      if (isAts())
        return atsExec;
      return type == Ttype::TransExec or type == Ttype::UntransExec;
    }

    /// Return true if the request is for a PCIE address translation service.
    bool isAts() const
    { return type == Ttype::PcieAts; }

    /// Return true if the request is for a PCIE address translation service for exec permission.
    bool isAtsExec() const
    { return isAts() and atsExec; }

    /// Return true if the request is for a PCIE message request.
    bool isMessage() const
    { return type == Ttype::PcieMessage; }

  };


  /// Model an IOMMU.
  class Iommu
  {
  public:

    static constexpr Capabilities fullyCapable = {
      .fields = {
        .version        = 0x10,
        .sv32           = 1,
        .sv39           = 1,
        .sv48           = 1,
        .sv57           = 1,
        .reserved0      = 0,
        .svrsw60t59b    = 1,
        .svpbmt         = 1,
        .sv32x4         = 1,
        .sv39x4         = 1,
        .sv48x4         = 1,
        .sv57x4         = 1,
        .reserved1      = 0,
        .amo_mrif       = 1,
        .msi_flat       = 1,
        .msi_mrif       = 1,
        .amo_hwad       = 1,
        .ats            = 1,
        .t2gpa          = 1,
        .end            = 1,
        .igs            = unsigned(IgsMode::Both),
        .hpm            = 1,
        .dbg            = 1,
        .pas            = 56,
        .pd8            = 1,
        .pd17           = 1,
        .pd20           = 1,
        .qosid          = 1,
        .nl             = 1,
        .s              = 1,
        .reserved2      = 0,
        .custom         = 0,
      }
    };

    struct Parameters
    {
      uint64_t baseAddress = 0;
      uint64_t size = 0x1000;
      uint64_t memorySize = 1ull << 32;

      uint64_t capabilities = fullyCapable.value;
      uint32_t fctl = 0;

      // Set this to true to automatically process commands from the CQ when
      // writing to cqt.
      bool autoProcessCommands = true;

      // These indicate the legal values for ddtp.iommu_mode. At least one
      // must be true.
      bool ddtp1LvlLegal = true;
      bool ddtp2LvlLegal = true;
      bool ddtp3LvlLegal = true;

      unsigned ddtCacheSize = 64;
      unsigned pdtCacheSize = 128;

      unsigned rcidWidth = 12;
      unsigned mcidWidth = 12;
      unsigned numHpm = 31;
      unsigned hpmWidth = 64;
      unsigned numIntVec = 16;

      // Report fault on PMP/PMA violation on explicit access
      bool reportExplicitPmpViolation = true;

      // Set this to true to add the offset of the pdte/PC to GPA prior to
      // stage 2 translation when locating process context (in which case, if a
      // fault occurs during translation, the iotval2 will include an offset)
      bool addPdteOffsetBeforeStage2 = false;
    };

    /// Constructor: Define an IOMMU with memory mapped registers at the given memory
    /// address covering the memory address range [addr, addr + size - 1]. The
    /// capabilities CSR is set to the given value and the Iommu reset according to the
    /// given capabilities. The constructed object is not usable until the callbacks for
    /// memory access and address translation defined using the callback related methods
    /// below.
    Iommu(uint64_t addr, uint64_t size, uint64_t memorySize, uint64_t capabilities = fullyCapable.value) :
      Iommu({
        .baseAddress = addr,
        .size = size,
        .memorySize = memorySize,
        .capabilities = capabilities,
      })
    {}

    Iommu(const Parameters & params) :
      mmu_(0, 4096, 0),
      pmaMgr_(params.memorySize)
    {
      mmu_.setIsReadableCallback([this](uint64_t addr) -> bool {
        return isPmpReadable(addr) and isPmaReadable(addr);
      });
      mmu_.setIsWritableCallback([this](uint64_t addr) -> bool {
        return isPmpWritable(addr) and isPmaWritable(addr);
      });
      mmu_.setMemReadCallbackWithCorruption([this](uint64_t addr, bool bigEndian, unsigned size, uint64_t& data, bool& corrupted) -> bool {
        return memRead(addr, size, bigEndian, data, corrupted);
      });
      mmu_.setMemWriteCallback([this](uint64_t addr, bool bigEndian, unsigned size, uint64_t data) -> bool {
        return memWrite(addr, size, bigEndian, data);
      });
      setParams(params);
      reset();
    }

    Parameters getParams() { return params_; }

    void setParams(const Parameters & params);

    bool legalDdtpMode(Ddtp::Mode mode) const
    {
      if (mode == Ddtp::Mode::Off or mode == Ddtp::Mode::Bare)  return true;
      if (mode == Ddtp::Mode::Level1 and params_.ddtp1LvlLegal) return true;
      if (mode == Ddtp::Mode::Level2 and params_.ddtp2LvlLegal) return true;
      if (mode == Ddtp::Mode::Level3 and params_.ddtp3LvlLegal) return true;
      return false;
    }

    unsigned deviceIdWidth() const
    {
      bool extended = capabilities_.fields.msi_flat;
      if (params_.ddtp3LvlLegal) return 24;
      if (params_.ddtp2LvlLegal) return extended ? 15 : 16;
      if (params_.ddtp1LvlLegal) return extended ? 6 : 7;
      assert(0);
      return 0;
    }

    bool beWritable() const { return capabilities_.fields.end; }
    bool wsiWritable() const { return capabilities_.fields.igs == unsigned(IgsMode::Both); }
    bool gxlWritable() const
    {
      bool gxl0Legal = capabilities_.fields.sv39x4 or capabilities_.fields.sv48x4 or capabilities_.fields.sv57x4;
      bool gxl1Legal = capabilities_.fields.sv32x4;
      return gxl0Legal and gxl1Legal;
    }

    /// Return true if the memory region of this IOMMU contains the given address.
    bool containsAddr(uint64_t addr) const
    {
      if (addr >= params_.baseAddress and addr < params_.baseAddress + params_.size)
        return true;
      return isPmpRegAddr(addr) or isPmaRegAddr(addr);
    }

    bool cqFull() const { return (cqt_ + 1) % cqb_.capacity() == cqh_; }
    bool fqFull() const { return (fqt_ + 1) % fqb_.capacity() == fqh_; }
    bool pqFull() const { return (pqt_ + 1) % pqb_.capacity() == pqh_; }

    bool cqEmpty() const { return cqt_ == cqh_; }
    bool fqEmpty() const { return fqt_ == fqh_; }
    bool pqEmpty() const { return pqt_ == pqh_; }

    /// Return true if the given address is in the physical memory protection (PMP) memory
    /// mapped registers associated with this IOMMU.
    bool isPmpRegAddr(uint64_t addr) const
    { return isPmpcfgAddr(addr) or isPmpaddrAddr(addr); }

    /// Return true if given address in the region associated with the physical memory
    /// protection configuration registers (PMPCFG).
    bool isPmpcfgAddr(uint64_t addr) const
    {
      if (pmpEnabled_)
        return addr >= pmpcfgAddr_ and addr < pmpcfgAddr_ + pmpcfgCount_ * 8;
      return false;
    }

    /// Return true if given address in the region associated with the physical memory
    /// protection address registers (PMPADDR).
    bool isPmpaddrAddr(uint64_t addr) const
    {
      if (pmpEnabled_)
        return addr >= pmpaddrAddr_ and addr < pmpaddrAddr_ + pmpaddrCount_ * 8;
      return false;
    }

    /// Return true if the given address is in the physical memory attribute (PMA) memory
    /// mapped registers associated with this IOMMU.
    bool isPmaRegAddr(uint64_t addr) const
    { return isPmacfgAddr(addr); }

    /// Return true if given address in the region associated with the physical memory
    /// attribute configuration registers (PMACFG).
    bool isPmacfgAddr(uint64_t addr) const
    {
      if (pmaEnabled_)
        return addr >= pmacfgAddr_ and addr < pmacfgAddr_ + pmacfgCount_ * 8;
      return false;
    }

    /// Return true if physical memory protection is enabled.
    bool isPmpEnabled() const
    { return pmpEnabled_; }

    /// Return true if physical memory attributes are enabled.
    bool isPmaEnabled() const
    { return pmaEnabled_; }

    /// Return the physical address mask based on capabilities.PAS field.
    /// This mask is used to enforce the physical address size supported by the IOMMU.
    uint64_t getPaMask() const
    { return (1ULL << capabilities_.fields.pas) - 1; }

    /// Return the PPN mask (physical page number mask) based on capabilities.PAS field.
    /// This is the physical address mask shifted right by 12 bits (page size).
    uint64_t getPpnMask() const
    { return getPaMask() >> 12; }

    /// Read a memory mapped register associated with this IOMMU. Return true on
    /// success. Return false leaving value unmodified if addr is not in the range of this
    /// IOMMU or if size/alignment is not valid. For example, if this IOMMMU is mapped at
    /// address x, then calling read(x, 8, value) will set value to that of the
    /// CAPABILITES CSR; and calling read(x+8, 4, value) will set value to that of the
    /// FCTL CSR.
    bool read(uint64_t addr, unsigned size, uint64_t& value) const;

    bool readCsr(uint64_t offset, unsigned size, uint64_t &value) const;

    uint64_t readCapabilities() const               { return capabilities_.value; }
    uint32_t readFctl() const                       { return fctl_.value; }
    uint64_t readDdtp() const                       { return ddtp_.value; }
    uint64_t readCqb() const                        { return cqb_.value; }
    uint32_t readCqh() const                        { return cqh_; }
    uint32_t readCqt() const                        { return cqt_; }
    uint64_t readFqb() const                        { return fqb_.value; }
    uint32_t readFqh() const                        { return fqh_; }
    uint32_t readFqt() const                        { return fqt_; }
    uint64_t readPqb() const                        { return pqb_.value; }
    uint32_t readPqh() const                        { return pqh_; }
    uint32_t readPqt() const                        { return pqt_; }
    uint32_t readCqcsr() const                      { return cqcsr_.value; }
    uint32_t readFqcsr() const                      { return fqcsr_.value; }
    uint32_t readPqcsr() const                      { return pqcsr_.value; }
    uint32_t readIpsr() const                       { return ipsr_.value; }
    uint32_t readIocountovf() const;
    uint32_t readIocountinh() const                 { return iocountinh_.value; }
    uint64_t readIohpmcycles() const                { return iohpmcycles_.value; }
    uint64_t readTrReqIova() const                  { return tr_req_iova_.value; }
    uint64_t readTrReqCtl() const                   { return tr_req_ctl_.value; }
    uint64_t readTrResponse() const                 { return tr_response_.value; }
    uint32_t readIommuQosid() const                 { return iommu_qosid_.value; }
    uint64_t readIcvec() const                      { return icvec_.value; }
    uint64_t readIohpmctr(unsigned index) const     { return iohpmctr_.at(index-1); }
    uint64_t readIohpmevt(unsigned index) const     { return iohpmevt_.at(index-1).value; }
    uint64_t readMsiAddr(unsigned index) const      { return msi_cfg_tbl_.at(index).regs.msi_addr; }
    uint32_t readMsiData(unsigned index) const      { return msi_cfg_tbl_.at(index).regs.msi_data; }
    uint32_t readMsiVecCtl(unsigned index) const    { return msi_cfg_tbl_.at(index).regs.msi_vec_ctl; }

    /// Write a memory mapped register associated with this IOMMU. Return true on
    /// success. Return false if addr is not in the range of this IOMMU or if
    /// size/alignment is not valid. See the read method for info about addr.
    bool write(uint64_t addr, unsigned size, uint64_t value);

    bool writeCsr(uint64_t offset, unsigned size, uint64_t value);

    /// The following methods write 32- or 64-bit values into the specified CSR according to the
    /// rules outlined in the IOMMU specification. For 64-bit CSRs, either the entire 64-bit value
    /// may be written or just the upper or lower 32 bits. This is determined by the wordMask
    /// parameter: when wordMask is 1, only the least-significant word is written, when 2, only the
    /// upper, and when 3, both. A few of the CSRs have an index parameter which specifies which CSR
    /// in the array to access. For iohpmctr and iohpmevt, these indices are 1-based.
    void writeFctl(uint32_t data);
    void writeDdtp(uint64_t data, unsigned wordMask);
    void writeCqb(uint64_t data, unsigned wordMask);
    void writeCqt(uint32_t data);
    void writeFqb(uint64_t data, unsigned wordMask);
    void writeFqh(uint32_t data);
    void writePqb(uint64_t data, unsigned wordMask);
    void writePqh(uint32_t data);
    void writeCqcsr(uint32_t data);
    void writeFqcsr(uint32_t data);
    void writePqcsr(uint32_t data);
    void writeIpsr(uint32_t data);
    void writeIocountinh(uint32_t data);
    void writeIohpmcycles(uint64_t data, unsigned wordMask);
    void writeTrReqIova(uint64_t data, unsigned wordMask);
    void writeTrReqCtl(uint64_t data, unsigned wordMask);
    void writeIommuQosid(uint32_t data);
    void processDebugTranslation();
    void writeIcvec(uint64_t data, unsigned wordMask);
    void writeIohpmctr(unsigned index, uint64_t data, unsigned wordMask);
    void writeIohpmevt(unsigned index, uint64_t data, unsigned wordMask);
    void writeMsiAddr(unsigned index, uint64_t data, unsigned wordMask);
    void writeMsiData(unsigned index, uint32_t data);
    void writeMsiVecCtl(unsigned index, uint32_t data);

    enum class IpsrEvent
      {
        None,
        NewFault,
        NewPageRequest,
        HpmOverflow,
      };

    void signalInterrupt(unsigned vector);
    void releasePendingInterrupt(unsigned vector);
    void sendMsi(unsigned vector);
    void updateIpsr(IpsrEvent event = IpsrEvent::None);

    /// Increment the iohpmcycles performance monitoring counter by one cycle.
    /// This should be called once per cycle. Handles overflow detection and
    /// interrupt generation
    void incrementIohpmcycles();

    /// Count a performance monitoring event. This will increment any iohpmctr
    /// counters configured to count this event type, subject to filtering.
    /// @param eventId The event type to count
    /// @param pv Process ID valid flag
    /// @param pid Process ID
    /// @param pscv Process Supervisor Context ID valid (for IDT=1)
    /// @param pscid Process Supervisor Context ID (for IDT=1)
    /// @param did Device ID
    /// @param gscv Guest Supervisor Context ID valid (for IDT=1)
    /// @param gscid Guest Supervisor Context ID (for IDT=1)
    void countEvent(HpmEventId eventId, bool pv = false, uint32_t pid = 0,
                    bool pscv = false, uint32_t pscid = 0, uint32_t did = 0,
                    bool gscv = false, uint32_t gscid = 0);

    bool processCommand();

    /// Process pending commands in the command queue. This should be called periodically
    /// or when the command queue tail pointer is updated.
    void processCommandQueue();

    /// Leaf PTE attributes returned from a successful address translation. For a
    /// two-stage translation these are the combined attributes of both stages (see
    /// translate_): permissions are AND-ed, global comes from the first stage only, and
    /// pageSize is the smaller of the two leaf page sizes.
    struct PteAttribs {
      bool read   = false;
      bool write  = false;   // True only if writable AND dirty (no write fault would occur)
      bool exec   = false;
      bool global = false;
      bool dirty  = false;
      uint64_t pageSize = 0; // Leaf page size in bytes (0 means unconstrained, e.g. Bare stage)
    };

    /// Results of MSI address translation, surfaced for an ATS completion / verification.
    /// isMsi is set when the address resolved through the MSI page tables; for MRIF-mode
    /// entries isMrif is set and mrifNid / mrifAddr carry the notice id and destination
    /// MRIF address. The U (untranslatedOnly) ATS bit is isMsi && isMrif.
    struct AtsMsiInfo {
      bool isMsi = false;
      bool isMrif = false;
      uint32_t mrifNid = 0;
      uint64_t mrifAddr = 0;
    };

    /// Translated address (GPA or SPA) and PBMT of corresponding leaf PTE. Used for
    /// design verification.
    struct PbmtInfo {
      uint64_t addr = 0;
      unsigned pbmt = 0;
    };

    /// Perform an address translation request. Return true on success and false on fail.
    /// Report fault cause on fail. Optionally returns the combined leaf-PTE attributes
    /// (attribs) and MSI translation results (msiInfo), both used to build an ATS
    /// translation completion.
    ///
    /// If pbmtInfo is non-null, it will be filled with the supervisor physical addresses
    /// (SPAs) and corresponding PBMTs of the implicit (stage 2) translations and the SPA
    /// of the final stage2 translation and the corresponding effective PBMT (PBMT of VS
    /// stage combined with that of G stage).
    bool translate(const IommuRequest& req, uint64_t& pa, unsigned& cause,
                   PteAttribs* attribs = nullptr, AtsMsiInfo* msiInfo = nullptr,
                   std::vector<PbmtInfo>* pbmtInfo = nullptr);

    /// Perform an ATS (Address Translation Services) translation request. This method
    /// handles PCIe ATS Translation Requests according to RISC-V IOMMU spec section 3.6.
    /// Returns true on success with translated address, false on failure with appropriate
    /// response code. The response parameter contains the ATS completion response fields.
    struct AtsResponse {

      enum Status {
        Success = 0,
        UnsupportedRequest = 1,
        CompleterAbort = 4,
      };

      Status status = Status::Success;
      uint64_t translatedAddr = 0; // Translated address (SPA or GPA based on T2GPA)
      bool readPerm = false;       // R bit in ATS completion
      bool writePerm = false;      // W bit in ATS completion
      bool execPerm = false;       // X bit in ATS completion
      bool privMode = false;       // Priv bit in ATS completion
      bool noSnoop = false;        // N bit in ATS completion (always 0 per spec)
      bool cxlIo = false;          // CXL.io bit in ATS completion
      bool global = false;         // Global bit in ATS completion
      uint32_t ama = 0;            // AMA field in ATS completion (default 000b)
      bool untranslatedOnly = false; // U bit - for MRIF mode MSI addresses
      bool sizeIsLarge = false;    // S bit - translation range is larger than 4KiB (superpage)

      bool successful() const { return status == Status::Success; }

      void setStatus(bool translationSuccessful, unsigned cause)
      {
        if (translationSuccessful or
          cause == 12 or cause == 13 or cause == 15 or // page faults
          cause == 20 or cause == 21 or cause == 23 or // guest page faults
          cause == 266 or cause == 262 // invalid PDT entry and/or MSI PTE
        )
          status = Status::Success;
        else if (
          cause == 1 or cause == 5 or cause == 7 or        // Access faults
          cause == 261 or cause == 263 or                  // MSI PTE faults
          cause == 265 or cause == 267 or                  // PDT entry faults
          cause == 268 or cause == 269 or cause == 270 or  // Data corruption
          cause == 274                                     // Stage1/2 data corruption
        )
          status = Status::CompleterAbort;
        else
          status = Status::UnsupportedRequest;
      }
    };

    AtsResponse::Status atsTranslate(const IommuRequest& req, AtsResponse& response, unsigned& cause,
                                     AtsMsiInfo* msiInfo = nullptr);

    void atsPageRequest(const PageRequest& req);

    /// Device calls this when it completes an ATS invalidation request
    /// Per spec: ATS.INVAL command doesn't complete until this is called (or timeout)
    /// @param devId Device ID that completed the invalidation
    /// @param itagVector Bitmap of ITAGs being completed (bit i = 1 means ITAG i completed)
    /// @param completionCount Expected number of completion messages (per PCIe ATS spec)
    void atsInvalidationCompletion(uint32_t devId, uint32_t itagVector, uint8_t completionCount);

    /// Device calls this when an ATS invalidation times out
    /// @param itagVector Bitmap of ITAGs that timed out
    void atsInvalidationTimeout(uint32_t itagVector);

    /// Check if there are pending ATS invalidation requests
    bool hasPendingAtsInvals() const { return anyItagBusy(); }

    /// Perform a memory read operation on behalf of a device. The request is used to
    /// perform address translation and if the translation is successful the system
    /// physical memory is read and the value placed in data. Return true on success and
    /// false on failure. This interface belongs in the bridge but we don't have a bridge
    /// model.
    bool readForDevice(const IommuRequest& req, uint64_t& data, unsigned& cause);

    /// Perform a memory write operation on behalf of a device. The request is used to
    /// perform address translation and if the translation is successful the system
    /// physical memory is written with the provided data. Return true on success and
    /// false on failure. This interface belongs in the bridge but we don't have a bridge
    /// model.
    bool writeForDevice(const IommuRequest& req, uint64_t data, unsigned& cause);

    /// Define a callback to be used by this object to read physical memory. The callback
    /// should perform PMA/PMP checks and return true on success (setting data to the read
    /// value) and false on failure. In the case of data corruption, the callback should set
    /// corrupted to true and return false.
    void setMemReadCb(const std::function<bool(uint64_t addr, unsigned size, uint64_t& data, bool& corrupted)>& cb)
    { memRead_ = cb; }

    /// Define a callback to be used by this object to write physical memory. The callback
    /// should perform PMA/PMP checks and return true on success and false on failure.
    void setMemWriteCb(const std::function<bool(uint64_t addr, unsigned size, uint64_t data)>& cb)
    { memWrite_ = cb; }

    void setSendInvalReqCb(const std::function<void(uint32_t devId, uint32_t pid, bool pv, uint64_t address, bool global, InvalidationScope scope, uint8_t itag)> & cb)
    { sendInvalReq_ = cb; }

    void setSendPrgrCb(const std::function<void(uint32_t devId, uint32_t pid, bool pv, uint32_t prgi, uint32_t resp_code, bool dsv, uint32_t dseg)> & cb)
    { sendPrgr_ = cb; }

    void setSignalWiredInterruptCb(const std::function<void(unsigned vector, bool assert)>& cb)
    { signalWiredInterrupt_ = cb; }

    /// Configure the capabilities register using a mask.
    void configureCapabilities(uint64_t value);

    /// Reset the IOMMU by resetting all CSRs to their default values.
    void reset();

    /// Load device context given a device id. Return true on success and false on
    /// failure. Set cause to failure cause on failure.
    bool loadDeviceContext(unsigned devId, DeviceContext& dc, unsigned& cause);

    /// Load process context given a device context and a process id. Return true on
    /// success and false on failure. Set cause to failure cause on failure.
    /// If a guest page fault occurs during PDT walk, faultGpa and faultIsImplicit
    /// are set to the faulting GPA and true respectively.
    bool loadProcessContext(const DeviceContext& dc, unsigned pid,
                            ProcessContext& pc, unsigned& cause,
                            uint64_t& faultGpa, bool& faultIsImplicit,
                            std::vector<PbmtInfo>* info);

    /// Overloaded version with device ID for PDT cache support
    bool loadProcessContext(const DeviceContext& dc, unsigned devId, unsigned pid,
                            ProcessContext& pc, unsigned& cause,
                            uint64_t& faultGpa, bool& faultIsImplicit,
                            std::vector<PbmtInfo>* info);

    /// Return true if this IOMMU uses wired interrupts. Return false it it uses message
    /// signaled interrupts (MSI). This is for interrupting the core in case of a fault.
    bool wiredInterrupts() const;

    /// Return the device directory table leaf entry size.
    static unsigned devDirTableLeafSize(bool extended)
    { return extended ? sizeof(ExtendedDeviceContext) : sizeof(BaseDeviceContext); }

    /// Return the pagesize.
    unsigned pageSize() const
    { return pageSize_; }

    /// Read physical memory. Byte swap if bigEnd is true. Return true on success. Return
    /// false on failure (Failed PMA/PMP/PAS check).
    bool memRead(uint64_t addr, unsigned size, bool bigEnd, uint64_t& data, bool& corrupted)
    {
      corrupted = false;
      if (size == 0 or size > 8)
        return false;

      if ( ((size - 1) & size) != 0 )
        return false;    // Not a power of 2.

      // Check if address exceeds the physical address space size (PAS)
      if ((addr & ~getPaMask()) != 0)
        return false;

      if (not isPmpReadable(addr, size) or not isPmaReadable(addr))
        return false;

      uint64_t val = 0;
      if (not memRead_(addr, size, val, corrupted))
        return false;

      if (bigEnd)
        {
          val = __builtin_bswap64(val);
          val = val >> ((8 - size)*8);
        }

      data = val;
      return true;
    }

    /// Write physical memory byte-swapping first if bigEnd it true. Return true on
    /// success. Return false on failure (Failed PMA/PMP/PAS check).
    bool memWrite(uint64_t addr, unsigned size, bool bigEnd, uint64_t data)
    {
      if (size == 0 or size > 8)
        return false;

      if ( ((size - 1) & size) != 0 )
        return false;    // Not a power of 2.

      // Check if address exceeds the physical address space size (PAS)
      if ((addr & ~getPaMask()) != 0)
        return false;

      if (not isPmpWritable(addr, size) or not isPmaWritable(addr))
        return false;

      if (bigEnd)
        {
          data = __builtin_bswap64(data);
          data = data >> ((8 - size)*8);
        }

      return memWrite_(addr, size, data);
    }

    /// If physical memory protection is not enabled, return true; otherwise, return true
    /// if the PMP grants read access for the given address. Privilege mode of supervisor
    /// is used because IOMMU is a bus access initiator, not a machine-mode hart, and
    /// therefore PMP checks are applied even when pmpcfg.L=0. The check covers all the
    /// bytes of the access (addr to addr + size - 1): a PMP entry that grants access to
    /// the bytes actually accessed must not be rejected because of a larger assumed size.
    /// The default size is that of a PTE or a device/process context double word.
    bool isPmpReadable(uint64_t addr, unsigned size = 8) const
    {
      if (not pmpEnabled_)
        return true;
      Pmp pmp = pmpMgr_.getPmp(PrivilegeMode::Supervisor, addr, size);
      return pmp.isRead();
    }

    /// See comment for isPmpReadable()
    bool isPmpWritable(uint64_t addr, unsigned size = 8) const
    {
      if (not pmpEnabled_)
        return true;
      const Pmp& pmp = pmpMgr_.getPmp(PrivilegeMode::Supervisor, addr, size);
      return pmp.isWrite();
    }

    /// See comment for isPmpReadable()
    bool isPmpExecutable(uint64_t addr) const
    {
      if (not pmpEnabled_)
        return true;
      const Pmp& pmp = pmpMgr_.getPmp(PrivilegeMode::Supervisor, addr, 4 /*size*/);
      return pmp.isExec();
    }

    /// If physical memory attribute is not enabled, return true; otherwise, return true
    /// if the PMA grants read access for the given address.
    bool isPmaReadable(uint64_t addr) const
    {
      if (not pmaEnabled_)
        return true;
      auto pma = pmaMgr_.getPma(addr);
      return pma.isRead();
    }

    /// If physical memory attribute is not enabled, return true; otherwise, return true
    /// if the PMA grants read access for the given address.
    bool isPmaWritable(uint64_t addr) const
    {
      if (not pmaEnabled_)
        return true;
      auto pma = pmaMgr_.getPma(addr);
      return pma.isWrite();
    }

    /// If physical memory attribute is not enabled, return true; otherwise, return true
    /// if the PMA grants execute access for the given address.
    bool isPmaExecutable(uint64_t addr) const
    {
      if (not pmaEnabled_)
        return true;
      auto pma = pmaMgr_.getPma(addr);
      return pma.isExec();
    }

    /// Return true if device context has extended format.
    bool isDcExtended() const
    { return capabilities_.fields.msi_flat; }

    /// Return true if the device directory table is big endian.
    bool devDirBigEnd() const
    { return fctl_.fields.be; }  // Cached FCTL.BE

    /// Return true if the second-stage page table is big endian.
    bool stage2BigEnd() const
    { return fctl_.fields.be; }

    /// Return true if the MIS page table is big endian.
    bool msiBigEnd() const
    { return fctl_.fields.be; }

    /// Return true if the fault-queue is big endina.
    bool faultQueueBigEnd() const
    { return fctl_.fields.be; }

    /// Read the process context at the given address following the endianness specified
    /// by the given device context. Return true on success and false on failure.
    bool readProcessContext(const DeviceContext& dc, uint64_t addr, ProcessContext& pc, bool& corrupted)
    {
      uint64_t ta = 0, fsc = 0;
      bool bigEnd = dc.sbe();
      if (not memRead(addr, 8, bigEnd, ta, corrupted) or not memRead(addr+8, 8, bigEnd, fsc, corrupted))
        return false;
      pc.set(ta, fsc);
      return true;
    }

    /// Write the given process directory table entry the given address following the
    /// endianness specified by the given device context. Return true on success and false
    /// on failure.
    bool writeProcDirTableEntry(const DeviceContext& dc, uint64_t addr, uint64_t pdte)
    {
      bool bigEnd = dc.sbe();
      return memWrite(addr, 8, bigEnd, pdte);
    }

    /// Write the given process context to the given address following the endianness
    /// specified by the given device context. Return true on success and false on
    /// failure.
    bool writeProcessContext(const DeviceContext& dc, uint64_t addr, const ProcessContext& pc)
    {
      bool bigEnd = dc.sbe();
      return ( memWrite(addr,   8, bigEnd, pc.ta()) and
               memWrite(addr+8, 8, bigEnd, pc.fsc()) );
    }

    /// Write the given device directory table entry to the given address honoring the
    /// endinaness of the device directory table. Return true on success and false on
    /// failure.
    bool writeDevDirTableEntry(uint64_t addr, uint64_t ddte)
    {
      bool bigEnd = devDirBigEnd();
      return memWrite(addr, 8, bigEnd, ddte);
    }

    /// Write to memory, at the given address, he base/extended part of the given device
    /// context based on whether or not the device is extended. Honor the endianness of the
    /// device directory table. Return true on success and false on failure.
    bool writeDeviceContext(uint64_t addr, const DeviceContext& dc)
    {
      bool bigEnd = devDirBigEnd();

      bool ok = memWrite(addr, 8, bigEnd, dc.transControl().value_);
      addr += 8;
      ok = memWrite(addr, 8, bigEnd, dc.iohgatp()) and ok;
      addr += 8;
      ok = memWrite(addr, 8, bigEnd, dc.transAttrib().value_) and ok;
      addr += 8;
      ok = memWrite(addr, 8, bigEnd, dc.firstStageContext()) and ok;
      addr += 8;

      if (isDcExtended())
        {
          ok = memWrite(addr, 8, bigEnd, dc.msiTablePointer()) and ok;
          addr += 8;
          ok = memWrite(addr, 8, bigEnd, dc.fullMsiMask()) and ok;
          addr += 8;
          ok = memWrite(addr, 8, bigEnd, dc.fullMsiPattern()) and ok;
          addr += 8;
          ok = memWrite(addr, 8, bigEnd, 0) and ok; // Reserved field.
        }
      return ok;
    }

    /// Fill the given vector with the address/value pairs corresponding to the ddte
    /// entries visited in the last device directory walk (loadDeviceContext).
    void lastDeviceDirectoryWalk(std::vector<std::pair<uint64_t, uint64_t>> &walk) const
    { walk = deviceDirWalk_; }

    /// Fill the given vector with the address/value pairs corresponding to the pdte
    /// entries visited in the last process directory walk (loadDeviceContext).
    void lastProcessDirectoryWalk(std::vector<std::pair<uint64_t, uint64_t>> &walk) const
    { walk = processDirWalk_; }

    /// Return true if the given command is an ATS command (has the correct opcode).
    static bool isAtsCommand(const AtsCommand& cmd)
    { return cmd.isAts(); }

    static bool isAtsInvalCommand(const AtsCommand& cmd)
    { return cmd.isInval(); }

    static bool isAtsPrgrCommand(const AtsCommand& cmd)
    { return cmd.isPrgr(); }

    /// Return true if the given command is an IODIR command (has the correct opcode).
    static bool isIodirCommand(const AtsCommand& cmd)
    { return cmd.isIodir(); }

    /// Return true if the given command is an IOFENCE command (has the correct opcode).
    static bool isIofenceCommand(const AtsCommand& cmd)
    { return cmd.isIofence(); }

    static bool isIofenceCCommand(const AtsCommand& cmd)
    { return cmd.isIofenceC(); }

    /// Return true if the given command is an IOTINVAL command (has the correct opcode).
    static bool isIotinvalCommand(const AtsCommand& cmd)
    { return cmd.isIotinval(); }

    static bool isIotinvalVmaCommand(const AtsCommand& cmd)
    { return cmd.isIotinvalVma(); }

    static bool isIotinvalGvmaCommand(const AtsCommand& cmd)
    { return cmd.isIotinvalGvma(); }

    /// Execute an ATS.INVAL command for address translation cache invalidation.
    /// Returns true if the command completed and the queue head should advance.
    /// Returns false if blocked waiting for ITAG availability.
    bool executeAtsInvalCommand(const AtsCommand& cmd);

    /// Execute an ATS.PRGR command for page request group response
    bool executeAtsPrgrCommand(const AtsCommand& cmd);

    /// Compute the maximum device ID mask based on iommu_mode and format.
    /// Returns a mask where bits beyond the supported device ID width are cleared.
    static uint32_t computeDevidMask(Ddtp::Mode mode, bool extended);

    /// Execute an IODIR command.
    /// Returns true if the command completed and the queue head should advance.
    /// Returns false if the command is illegal (cmd_ill set) and the head must not advance.
    bool executeIodirCommand(const AtsCommand& cmdData);

    /// Execute an IOFENCE.C command for command queue fence.
    /// Returns true if the command completed and the queue head should advance.
    /// Returns false if waiting for invalidations, reporting timeout, or memory fault.
    bool executeIofenceCCommand(const AtsCommand& cmdData);

    /// Retry a pending IOFENCE.C command after ATS invalidations complete.
    void retryPendingIofence();

    /// Helper function to execute the core IOFENCE.C logic (timeout check, memory ops, interrupt).
    /// Returns true if completed successfully, false if timeout reporting or memory fault.
    bool executeIofenceCCore(bool pr, bool pw, bool av, bool wsi, uint64_t addr, uint32_t data);

    /// Wait for all pending ATS invalidation requests to complete (legacy, for compatibility)
    /// Called by IOFENCE.C per spec requirement
    void waitForPendingAtsInvals();

    /// Execute an IOTINVAL command for page table cache invalidation (VMA or GVMA)
    /// Returns true if the command completed and the queue head should advance.
    /// Returns false if the command is illegal (cmd_ill set) and the head must not advance.
    bool executeIotinvalCommand(const AtsCommand& cmdData);


    /// Define the physical memory protection registers (pmp-config regs and pmp-addr
    /// regs). The registers are memory mapped at the given addresses.
    /// Return true on success and false on failure (addresses not double word aligned,
    /// counts are too large, counts are not consistent...).
    bool definePmpRegs(uint64_t pmpcfgAddr, unsigned pmpcfgCount,
                       uint64_t pmpaddrAddr, unsigned pmpaddrCount);

    /// Define the physical memory attribute registers (PMACFG).  The registers are memory
    /// mapped at the given address.  Return true on success and false on failure (address
    /// is not double word aligned, count too large...).
    bool definePmaRegs(uint64_t pmacfgAddr, unsigned pmacfgCount);

    /// Set the physical address width (in bits) used by the PMA manager. This
    /// affects the mask computation for PMACFG registers. Must be set before
    /// PMACFG registers are defined/updated.
    void setPhysAddrWidth(unsigned width)
    { pmaMgr_.setPhysAddrWidth(width); }

    bool dsv_ = false;

  protected:

    /// Helper to the translate method. Collect the PBMT of the implicit access
    /// translations done by stage1Translate. This is a no-op if info is the null pointer.
    /// Collected PBMTs are appended to the given vector.
    void getStage1Pbmts(std::vector<PbmtInfo>* info, bool stage1Ok, unsigned cause);

    /// Helper to the translate method. Collect the PBMT of the stage2Translate.  This is
    /// a no-op if info is the null pointer. Collected PBMT is appended to the given
    /// vector.
    void getStage2Pbmt(std::vector<PbmtInfo>* info, IosatpMode s1Mode, uint64_t spa);

    /// Helper to translate. Does translation but does not report fault cause on fail,
    /// instead, it sets cause and dtf to DC.tc.DTF.
    /// If a PDT guest fault occurs, pdtFaultGpa and pdtFaultIsImplicit are set.
    /// On success, pa is always the SPA. For a PCIe ATS request with DC.tc.T2GPA=1, the
    /// GPA that the completion must return is stored in t2gpa (if non-null); the caller
    /// is responsible for any PMP/PMA checks (on the SPA) and for returning the GPA.
    bool translate_(const IommuRequest& req, uint64_t& pa, unsigned& cause,
                    bool& dtf, uint64_t& pdtFaultGpa, bool& pdtFaultIsImplicit,
                    PteAttribs* attribs = nullptr, AtsMsiInfo* msiInfo = nullptr,
                    std::vector<PbmtInfo>* pbmtInfo = nullptr,
                    std::optional<uint64_t>* t2gpa = nullptr);

    /// Return true if given device context is mis-configured. See section 2.1.4 of IOMMMU
    /// spec.
    bool misconfiguredDc(const DeviceContext& dc) const;

    /// Return true if given process context is mis-configured. See section 2.2.4 of
    /// IOMMMU spec.
    bool misconfiguredPc(const ProcessContext& pc, bool sxl) const;

    /// Translate guest physical address gpa into host address pa using the MSI address
    /// translation process.
    bool msiTranslate(const DeviceContext& dc, const IommuRequest& req, uint64_t gpa,
                      uint64_t& pa, bool& isMrif, uint64_t& mrif, uint64_t& nppn,
                      unsigned& nid, unsigned& cause);

    /// Riscv stage 1 address translation. Optionally returns the leaf-PTE attributes
    /// (read/write/exec/global/dirty and page size) via attribs.
    bool stage1Translate(uint64_t iosatp, uint64_t iohgatp, PrivilegeMode pm, bool sxl, unsigned procId,
                         bool r, bool w, bool x, bool sum,
                         uint64_t va, bool gade, bool sade, bool sbe, uint64_t& gpa, unsigned& cause,
                         PteAttribs* attribs = nullptr);

    /// Riscv stage 2 address translation.
    /// If isPdtAccess is true, data corruption will be reported as fault 269 (PDT data corruption)
    /// instead of fault 274 (First/second-stage PT data corruption).
    /// Optionally returns the leaf-PTE attributes via attribs.
    bool stage2Translate(uint64_t iohgatp, PrivilegeMode pm, bool r, bool w, bool x,
                         uint64_t gpa, bool gade, bool sxl, uint64_t& pa, unsigned& cause,
                         bool isPdtAccess = false, PteAttribs* attribs = nullptr);

    /// Write given fault record to the fault queue which must not be full.
    void writeFaultRecord(const FaultRecord& record);

    void writePageRequest(const PageRequest& req);

    /// Called after a PMPCFG/PMPADDR CSR is changed to update the cached memory
    /// protection in PmpManager.
    void updateMemoryProtection();

    /// Called after a PMACFG CSR is changed to update the cached memory attributes in
    /// PmaManager.
    void updateMemoryAttributes(unsigned pmacfgIx);

    /// Check if CIP should be set based on CQCSR
    /// conditions. Returns true if cie=1 and any error condition is present.
    bool shouldSetCip() const;

    /// Set CIP bit in IPSR if conditions are met (called when CQCSR error bits change).
    void updateCip();

    /// Check if FIP should be set based on FQCSR
    /// conditions. Returns true if fie=1 and any error condition is present or new record added.
    bool shouldSetFip() const;

    /// Set FIP bit in IPSR if conditions are met (called when FQCSR error bits change or record added).
    void updateFip();

    /// Check if PIP should be set based on PQCSR conditions.
    bool shouldSetPip() const;

    /// Set PIP bit in IPSR if conditions are met.
    void updatePip();

    /// Return the configuration byte of a PMPCFG register corresponding to the PMPADDR
    /// register having the given index (index 0 corresponds to PMPADDR0). Given index
    /// must not be out of bounds.
    uint8_t getPmpcfgByte(unsigned pmpaddrIx) const
    {
      assert(pmpaddrIx < pmpaddrCount_);
      unsigned cfgIx = pmpaddrIx / 8;  // 1 PMPCFG reg for 8 PMPADDR regs.
      uint64_t cfgVal = pmpcfg_.at(cfgIx);
      unsigned cfgByteIx = pmpaddrIx % 8;
      uint8_t cfgByte = cfgVal >> (8*cfgByteIx);
      return cfgByte;
    }

    static bool reportedIfDtf(unsigned cause)
    {
      static std::array causes {
        256u, // All inbound transactions disallowed
        257u, // DDT entry load access fault
        258u, // DDT entry not valid
        259u, // DDT entry misconfigured
        268u, // DDT data corruption
        272u, // Internal data path error
        273u, // IOMMU MSI write access fault
      };
      return std::ranges::find(causes, cause) != causes.end();
    }

  private:

    Parameters params_;

    Capabilities    capabilities_{};
    Fctl            fctl_{};
    Ddtp            ddtp_{};
    Cqb             cqb_{};
    uint32_t        cqh_{};
    uint32_t        cqt_{};
    Fqb             fqb_{};
    uint32_t        fqh_{};
    uint32_t        fqt_{};
    Pqb             pqb_{};
    uint32_t        pqh_{};
    uint32_t        pqt_{};
    Cqcsr           cqcsr_{};
    Fqcsr           fqcsr_{};
    Pqcsr           pqcsr_{};
    Ipsr            ipsr_{};
    Iocountinh      iocountinh_{};
    Iohpmcycles     iohpmcycles_{};
    std::array<uint64_t, 31> iohpmctr_{};
    std::array<Iohpmevt, 31> iohpmevt_{};
    TrReqIova       tr_req_iova_{};
    TrReqCtl        tr_req_ctl_{};
    TrResponse      tr_response_{};
    IommuQosid      iommu_qosid_{};
    Icvec           icvec_{};
    std::array<MsiCfgTbl, 16> msi_cfg_tbl_{};
    std::array<bool, 16> msi_pending_{};  // Track pending interrupts for each MSI vector

    VirtMem mmu_;

    // This array says at which word offsets 4 and 8 byte accesses may be performed. A 4 byte access
    // may be performed to any offset at which an 8 byte access may be performed but the reverse is
    // not true. Reserved and custome offsets are indicated with 0.
    static constexpr std::array<unsigned, 1024/4> sizeAtWordOffset_ = {
//    0     8     16    24    32    40    48    56    64    72    80    88    96    104   112   120
      8, 4, 4, 0, 8, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 4, 4, 4, 4, 4, 4, 8, 4, 8, 4, 8, 4, 8, 4, //   0 - 127
      8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, // 128 - 255
      8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, // 256 - 383
      8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, // 384 - 511
      8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 8, 4, 4, 0, 0, 0, // 512 - 639
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8, 4, // 640 - 767
      8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, // 768 - 895
      8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, 8, 4, 4, 4, // 896 - 1023
    };

    const unsigned pageSize_ = 4096;

    // Address/ddte-value pairs of last device directory walk (loadDeviceContext).
    std::vector<std::pair<uint64_t, uint64_t>> deviceDirWalk_;

    // Address/pdte-value pairs of last process directory walk (loadDeviceContext).
    std::vector<std::pair<uint64_t, uint64_t>> processDirWalk_;

    std::function<bool(uint64_t addr, unsigned size, uint64_t& data, bool& corrupted)> memRead_ = nullptr;
    std::function<bool(uint64_t addr, unsigned size, uint64_t data)> memWrite_ = nullptr;

    std::function<void(uint32_t devId, uint32_t pid, bool pv, uint64_t address, bool global, InvalidationScope scope, uint8_t itag)> sendInvalReq_ = nullptr;
    std::function<void(uint32_t devId, uint32_t pid, bool pv, uint32_t prgi, uint32_t resp_code, bool dsv, uint32_t dseg)> sendPrgr_ = nullptr;

    std::function<void(unsigned vector, bool assert)> signalWiredInterrupt_ = nullptr;

    bool pmpEnabled_ = false;        // Physical memory protection (PMP)
    uint64_t pmpcfgCount_ = 0;       // Number of PMPCFG registers
    uint64_t pmpaddrCount_ = 0;      // Number of PMPADDR registers
    uint64_t pmpcfgAddr_ = 0;        // Address of first PMPCFG register
    uint64_t pmpaddrAddr_ = 0;       // Address of first PMPADDR register

    std::vector<uint64_t> pmpcfg_;   // Cached values of PMPCFG registers
    std::vector<uint64_t> pmpaddr_;  // Cached values of PMPADDR registers

    PmpManager pmpMgr_;

    bool pmaEnabled_ = false;        // Physical memory attributes (PMA)
    uint64_t pmacfgCount_ = 0;       // Count of PMACFG registers
    uint64_t pmacfgAddr_ = 0;        // Address of first PMACFG register

    std::vector<uint64_t> pmacfg_;   // Cached values of PMACFG registers

    PmaManager pmaMgr_;

    // IOMMU Directory Cache structures for DDT and PDT caching
    struct DdtCacheEntry {
      uint32_t deviceId{0};
      DeviceContext deviceContext;
      uint64_t timestamp{0};  // For LRU eviction
      bool valid{false};

      DdtCacheEntry() = default;
    };

    struct PdtCacheEntry {
      uint32_t deviceId{0};
      uint32_t processId{0};
      ProcessContext processContext;
      uint64_t timestamp{0};  // For LRU eviction
      bool valid{false};

      PdtCacheEntry() = default;
    };

    std::vector<DdtCacheEntry> ddtCache_;
    std::vector<PdtCacheEntry> pdtCache_;
    uint64_t cacheTimestamp_ = 0;  // Global timestamp for LRU

    /// Invalidate DDT cache entries based on device ID and DV flag
    void invalidateDdtCache(uint32_t deviceId, bool dv);

    /// Invalidate PDT cache entries based on device ID and process ID
    void invalidatePdtCache(uint32_t deviceId, uint32_t processId);

    /// Find DDT cache entry for given device ID
    DdtCacheEntry* findDdtCacheEntry(uint32_t deviceId);

    /// Find PDT cache entry for given device ID and process ID
    PdtCacheEntry* findPdtCacheEntry(uint32_t deviceId, uint32_t processId);

    /// Add or update DDT cache entry
    void updateDdtCache(uint32_t deviceId, const DeviceContext& dc);

    /// Add or update PDT cache entry
    void updatePdtCache(uint32_t deviceId, uint32_t processId, const ProcessContext& pc);

    // ATS Invalidation tracking using ITAGs (per spec: commands don't complete until device responds)
    // ITAG = Invalidation Tag, a hardware resource for tracking outstanding ATS invalidation requests
    struct ITagTracker {
      bool busy = false;              // Is this ITAG currently tracking a request?
      bool dsv = false;               // Destination segment valid
      uint8_t dseg = 0;               // Destination segment number
      uint16_t rid = 0;               // Requester ID (device function)
      uint32_t devId = 0;             // Full device ID (dseg << 16 | rid)
      bool pv = false;                // PASID valid
      uint32_t pid = 0;               // Process ID (PASID)
      uint64_t address = 0;           // Address being invalidated
      bool global = false;            // Global invalidation flag
      InvalidationScope scope = InvalidationScope::GlobalDevice;  // Invalidation scope
      uint8_t numRspRcvd = 0;         // Number of completion responses received
    };

    // Maximum number of ITAGs (matches riscv-iommu reference implementation)
    static constexpr size_t MAX_ITAGS = 2;
    std::array<ITagTracker, MAX_ITAGS> itagTrackers_;

    // Command queue stall state
    bool cqStalledForItag_ = false;           // CQ stalled waiting for free ITAG
    bool iofenceWaitingForInvals_ = false;    // IOFENCE waiting for ITAGs to complete
    bool atsInvalTimeout_ = false;            // At least one ATS.INVAL timed out

    // Blocked request storage (when no ITAG available)
    struct BlockedAtsInval {
      uint32_t devId;
      uint32_t pid;
      bool pv;
      bool dsv;
      uint8_t dseg;
      uint16_t rid;
      uint64_t address;
      bool global;
      InvalidationScope scope;
    };
    std::optional<BlockedAtsInval> blockedAtsInval_;

    // IOFENCE parameters (saved when IOFENCE needs to wait for invalidations)
    struct PendingIofence {
      bool pr, pw, av, wsi;
      uint64_t addr;
      uint32_t data;
    };
    std::optional<PendingIofence> pendingIofence_;

    // ITAG helper functions
    /// Allocate an ITAG for a new invalidation request
    /// Returns true if allocation succeeded, false if no ITAGs available
    bool allocateItag(uint32_t devId, bool dsv, uint8_t dseg, uint16_t rid,
                      bool pv, uint32_t pid, uint64_t address, bool global,
                      InvalidationScope scope, uint8_t& itag);

    /// Check if any ITAGs are currently busy (tracking outstanding requests)
    bool anyItagBusy() const;

    /// Count how many ITAGs are currently busy
    size_t countBusyItags() const;

    /// Try to retry a blocked ATS.INVAL command if an ITAG becomes available
    void retryBlockedAtsInval();
  };

  class IommuWrapper
  {
  public:

    using PbmtInfo = Iommu::PbmtInfo;

    IommuWrapper(uint64_t addr, uint64_t size, uint64_t memorySize, uint64_t capabilities = Iommu::fullyCapable.value) :
      IommuWrapper({
        .baseAddress = addr,
        .size = size,
        .memorySize = memorySize,
        .capabilities = capabilities,
      })
    {}

    IommuWrapper(const Iommu::Parameters & params) :
      iommu_(params),
      fp1_(fopen("init.cpp", "w")),
      fp2_(fopen("log.cpp", "w"))
    {
      if (!fp1_)
        throw std::runtime_error("Cannot open Iommu log file\n");
      if (!fp2_)
        throw std::runtime_error("Cannot open Iommu log file\n");
      fprintf(fp1_, "Iommu::Parameters params = {\n");
      fprintf(fp1_, "  .baseAddress = 0x%" PRIx64 "ull,\n", params.baseAddress);
      fprintf(fp1_, "  .size = 0x%" PRIx64 "ull,\n", params.size);
      fprintf(fp1_, "  .memorySize = 0x%" PRIx64 "ull,\n", params.memorySize);
      fprintf(fp1_, "  .capabilities = 0x%" PRIx64 "ull,\n", params.capabilities);
      fprintf(fp1_, "  .fctl = %uu,\n", params.fctl);
      fprintf(fp1_, "  .autoProcessCommands = %d,\n", params.autoProcessCommands);
      fprintf(fp1_, "  .ddtp1LvlLegal = %d,\n", params.ddtp1LvlLegal);
      fprintf(fp1_, "  .ddtp2LvlLegal = %d,\n", params.ddtp2LvlLegal);
      fprintf(fp1_, "  .ddtp3LvlLegal = %d,\n", params.ddtp3LvlLegal);
      fprintf(fp1_, "  .ddtCacheSize = %uu,\n", params.ddtCacheSize);
      fprintf(fp1_, "  .pdtCacheSize = %uu,\n", params.pdtCacheSize);
      fprintf(fp1_, "  .rcidWidth = %uu,\n", params.rcidWidth);
      fprintf(fp1_, "  .mcidWidth = %uu,\n", params.mcidWidth);
      fprintf(fp1_, "  .numHpm = %uu,\n", params.numHpm);
      fprintf(fp1_, "  .hpmWidth = %uu,\n", params.hpmWidth);
      fprintf(fp1_, "  .numIntVec = %uu,\n", params.numIntVec);
      fprintf(fp1_, "  .reportExplicitPmpViolation = %d,\n", params.reportExplicitPmpViolation);
      fprintf(fp1_, "};\n");
      fprintf(fp1_, "Iommu iommu(params);\n");
    }

    bool read(uint64_t addr, unsigned size, uint64_t& value) const { return iommu_.read(addr, size, value); }

    bool readCsr(uint64_t offset, unsigned size, uint64_t &value) const { return iommu_.read(offset, size, value); }

    uint64_t readCapabilities() const               { return iommu_.readCapabilities(); }
    uint32_t readFctl() const                       { return iommu_.readFctl(); }
    uint64_t readDdtp() const                       { return iommu_.readDdtp(); }
    uint64_t readCqb() const                        { return iommu_.readCqb(); }
    uint32_t readCqh() const                        { return iommu_.readCqh(); }
    uint32_t readCqt() const                        { return iommu_.readCqt(); }
    uint64_t readFqb() const                        { return iommu_.readFqb(); }
    uint32_t readFqh() const                        { return iommu_.readFqh(); }
    uint32_t readFqt() const                        { return iommu_.readFqt(); }
    uint64_t readPqb() const                        { return iommu_.readPqb(); }
    uint32_t readPqh() const                        { return iommu_.readPqh(); }
    uint32_t readPqt() const                        { return iommu_.readPqt(); }
    uint32_t readCqcsr() const                      { return iommu_.readCqcsr(); }
    uint32_t readFqcsr() const                      { return iommu_.readFqcsr(); }
    uint32_t readPqcsr() const                      { return iommu_.readPqcsr(); }
    uint32_t readIpsr() const                       { return iommu_.readIpsr(); }
    uint32_t readIocountovf() const                 { return iommu_.readIocountovf(); }
    uint32_t readIocountinh() const                 { return iommu_.readIocountinh(); }
    uint64_t readIohpmcycles() const                { return iommu_.readIohpmcycles(); }
    uint64_t readTrReqIova() const                  { return iommu_.readTrReqIova(); }
    uint64_t readTrReqCtl() const                   { return iommu_.readTrReqCtl(); }
    uint64_t readTrResponse() const                 { return iommu_.readTrResponse(); }
    uint32_t readIommuQosid() const                 { return iommu_.readIommuQosid(); }
    uint64_t readIcvec() const                      { return iommu_.readIcvec(); }
    uint64_t readIohpmctr(unsigned index) const     { return iommu_.readIohpmctr(index); }
    uint64_t readIohpmevt(unsigned index) const     { return iommu_.readIohpmevt(index); }
    uint64_t readMsiAddr(unsigned index) const      { return iommu_.readMsiAddr(index); }
    uint32_t readMsiData(unsigned index) const      { return iommu_.readMsiData(index); }
    uint32_t readMsiVecCtl(unsigned index) const    { return iommu_.readMsiVecCtl(index); }

    bool write(uint64_t addr, unsigned size, uint64_t value)
    {
      fprintf(fp2_, "iommu.write(0x%" PRIx64 "ull, %uu, 0x%" PRIx64 "ull);\n", addr, size, value);
      return iommu_.write(addr, size, value);
    }

    bool writeCsr(uint64_t offset, unsigned size, uint64_t value)
    {
      fprintf(fp2_, "iommu.writeCsr(0x%" PRIx64 "ull, %u, 0x%" PRIx64 "ull);\n", offset, size, value);
      return iommu_.writeCsr(offset, size, value);
    }

    void writeFctl(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeFctl(0x%xu);\n", data);
      iommu_.writeFctl(data);
    }

    void writeDdtp(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeDdtp(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeDdtp(data, wordMask);
    }

    void writeCqb(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeCqb(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeCqb(data, wordMask);
    }

    void writeCqt(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeCqt(0x%xu);\n", data);
      iommu_.writeCqt(data);
    }

    void writeFqb(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeFqb(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeFqb(data, wordMask);
    }

    void writeFqh(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeFqh(0x%xu);\n", data);
      iommu_.writeFqh(data);
    }

    void writePqb(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writePqb(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writePqb(data, wordMask);
    }

    void writePqh(uint32_t data)
    {
      fprintf(fp2_, "iommu.writePqh(0x%xu);\n", data);
      iommu_.writePqh(data);
    }

    void writeCqcsr(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeCqcsr(0x%xu);\n", data);
      iommu_.writeCqcsr(data);
    }

    void writeFqcsr(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeFqcsr(0x%xu);\n", data);
      iommu_.writeFqcsr(data);
    }

    void writePqcsr(uint32_t data)
    {
      fprintf(fp2_, "iommu.writePqcsr(0x%xu);\n", data);
      iommu_.writePqcsr(data);
    }

    void writeIpsr(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeIpsr(0x%xu);\n", data);
      iommu_.writeIpsr(data);
    }

    void writeIocountinh(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeIocountinh(0x%xu);\n", data);
      iommu_.writeIocountinh(data);
    }

    void writeIohpmcycles(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeIohpmcycles(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeIohpmcycles(data, wordMask);
    }

    void writeTrReqIova(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeTrReqIova(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeTrReqIova(data, wordMask);
    }

    void writeTrReqCtl(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeTrReqCtl(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeTrReqCtl(data, wordMask);
    }

    void writeIommuQosid(uint32_t data)
    {
      fprintf(fp2_, "iommu.writeIommuQosid(0x%xu);\n", data);
      iommu_.writeIommuQosid(data);
    }

    void writeIcvec(uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeIcvec(0x%" PRIx64 "ull, %uu);\n", data, wordMask);
      iommu_.writeIcvec(data, wordMask);
    }

    void writeIohpmctr(unsigned index, uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeIohpmctr(%uu, 0x%" PRIx64 "ull, %uu);\n", index, data, wordMask);
      iommu_.writeIohpmctr(index, data, wordMask);
    }

    void writeIohpmevt(unsigned index, uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeIohpmevt(%uu, 0x%" PRIx64 "ull, %uu);\n", index, data, wordMask);
      iommu_.writeIohpmevt(index, data, wordMask);
    }

    void writeMsiAddr(unsigned index, uint64_t data, unsigned wordMask)
    {
      fprintf(fp2_, "iommu.writeMsiAddr(%uu, 0x%" PRIx64 "ull, %uu);\n", index, data, wordMask);
      iommu_.writeMsiAddr(index, data, wordMask);
    }

    void writeMsiData(unsigned index, uint32_t data)
    {
      fprintf(fp2_, "iommu.writeMsiData(%uu, 0x%xu);\n", index, data);
      iommu_.writeMsiData(index, data);
    }

    void writeMsiVecCtl(unsigned index, uint32_t data)
    {
      fprintf(fp2_, "iommu.writeMsiVecCtl(%uu, 0x%xu);\n", index, data);
      iommu_.writeMsiVecCtl(index, data);
    }

    void incrementIohpmcycles()
    {
      fprintf(fp2_, "iommu.incrementIohpmcycles();\n");
      iommu_.incrementIohpmcycles();
    }

    bool processCommand()
    {
      fprintf(fp2_, "iommu.processCommand();\n");
      return iommu_.processCommand();
    }

    void processCommandQueue()
    {
      fprintf(fp2_, "iommu.processCommandQueue();\n");
      iommu_.processCommandQueue();
    }

    bool translate(const IommuRequest& req, uint64_t& pa, unsigned& cause)
    {
      fprintf(fp2_, "req.devId = 0x%xu;\n", req.devId);
      fprintf(fp2_, "req.hasProcId = %uu;\n", unsigned(req.hasProcId));
      fprintf(fp2_, "req.procId = 0x%xu;\n", req.procId);
      fprintf(fp2_, "req.iova = 0x%" PRIx64 "ull;\n", req.iova);
      fprintf(fp2_, "req.type = Ttype(%uu);\n", unsigned(req.type));
      fprintf(fp2_, "req.privMode = PrivilegeMode(%uu);\n", unsigned(req.privMode));
      fprintf(fp2_, "req.size = %uu;\n", req.size);
      fprintf(fp2_, "iommu.translate(req, pa, cause);\n");
      return iommu_.translate(req, pa, cause);
    }

    bool readForDevice(const IommuRequest& req, uint64_t& data, unsigned& cause)
    {
      fprintf(fp2_, "req.devId = 0x%xu;\n", req.devId);
      fprintf(fp2_, "req.hasProcId = %uu;\n", unsigned(req.hasProcId));
      fprintf(fp2_, "req.procId = 0x%xu;\n", req.procId);
      fprintf(fp2_, "req.iova = 0x%" PRIx64 "ull;\n", req.iova);
      fprintf(fp2_, "req.type = Ttype(%uu);\n", unsigned(req.type));
      fprintf(fp2_, "req.privMode = PrivilegeMode(%uu);\n", unsigned(req.privMode));
      fprintf(fp2_, "req.size = %uu;\n", req.size);
      fprintf(fp2_, "iommu.readForDevice(req, data, cause);\n");
      return iommu_.readForDevice(req, data, cause);
    }

    bool writeForDevice(const IommuRequest& req, uint64_t data, unsigned& cause)
    {
      fprintf(fp2_, "req.devId = 0x%xu;\n", req.devId);
      fprintf(fp2_, "req.hasProcId = %uu;\n", unsigned(req.hasProcId));
      fprintf(fp2_, "req.procId = 0x%xu;\n", req.procId);
      fprintf(fp2_, "req.iova = 0x%" PRIx64 "ull;\n", req.iova);
      fprintf(fp2_, "req.type = Ttype(%uu);\n", unsigned(req.type));
      fprintf(fp2_, "req.privMode = PrivilegeMode(%uu);\n", unsigned(req.privMode));
      fprintf(fp2_, "req.size = %uu;\n", req.size);
      fprintf(fp2_, "iommu.writeForDevice(req, 0x%" PRIx64 "ull, cause);\n", data);
      return iommu_.writeForDevice(req, data, cause);
    }

    void setMemReadCb(const std::function<bool(uint64_t addr, unsigned size, uint64_t& data, bool& corrupted)>& cb)
    {
      iommu_.setMemReadCb([this, cb](uint64_t addr, unsigned size, uint64_t& data, bool& corrupted) -> bool {
          bool result = cb(addr, size, data, corrupted);
          fprintf(fp1_, "mem.emplace_back(0x%" PRIx64 "ull, %uu, 0x%" PRIx64 "ull, %d, %d);\n", addr, size, data, result, corrupted);
          return result;
      });
    }

    void setMemWriteCb(const std::function<bool(uint64_t addr, unsigned size, uint64_t data)>& cb)
    {
      iommu_.setMemWriteCb(cb);
    }

    void configureCapabilities(uint64_t value)
    {
      fprintf(fp2_, "iommu.configureCapabilities(0x%" PRIx64 "ull);\n", value);
      iommu_.configureCapabilities(value);
    }

    void reset()
    {
      fprintf(fp2_, "iommu.reset();\n");
      iommu_.reset();
    }

    bool loadDeviceContext(unsigned devId, DeviceContext& dc, unsigned& cause)
    {
      fprintf(fp2_, "iommu.loadDeviceContext(0x%xu, dc, cause);\n", devId);
      bool result = iommu_.loadDeviceContext(devId, dc, cause);
      fprintf(fp2_, "// done\n");
      return result;
    }

    bool loadProcessContext(const DeviceContext& dc, unsigned pid, ProcessContext& pc,
                            unsigned& cause, uint64_t& faultGpa, bool& faultIsImplicit,
                            std::vector<PbmtInfo>* pbmtInfo)
    {
      auto ep = dc.extendedPart();
      fprintf(fp2_, "dc = DeviceContext(\n");
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.tc_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.iohgatp_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.ta_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.fsc_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.msiptp_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.msimask_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.msipat_);
      fprintf(fp2_, "  0x%" PRIx64 "ull\n", ep.reserved_);
      fprintf(fp2_, ");\n");
      fprintf(fp2_, "iommu.loadProcessContext(dc, 0x%xu, pc, cause, faultGpa, faultIsImplicit);\n", pid);
      return iommu_.loadProcessContext(dc, pid, pc, cause, faultGpa, faultIsImplicit, pbmtInfo);
    }

    bool loadProcessContext(const DeviceContext& dc, unsigned devId, unsigned pid,
                            ProcessContext& pc, unsigned& cause, uint64_t& faultGpa,
                            bool& faultIsImplicit, std::vector<PbmtInfo>* pbmtInfo)
    {
      auto ep = dc.extendedPart();
      fprintf(fp2_, "dc = DeviceContext(\n");
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.tc_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.iohgatp_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.ta_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.fsc_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.msiptp_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.msimask_);
      fprintf(fp2_, "  0x%" PRIx64 "ull,\n", ep.msipat_);
      fprintf(fp2_, "  0x%" PRIx64 "ull\n", ep.reserved_);
      fprintf(fp2_, ");\n");
      fprintf(fp2_, "iommu.loadProcessContext(dc, 0x%xu, 0x%xu, pc, cause, faultGpa, faultIsImplicit);\n", devId, pid);
      return iommu_.loadProcessContext(dc, devId, pid, pc, cause, faultGpa, faultIsImplicit, pbmtInfo);
    }

    bool definePmpRegs(uint64_t pmpcfgAddr, unsigned pmpcfgCount,
                       uint64_t pmpaddrAddr, unsigned pmpaddrCount)
    {
      fprintf(fp2_, "iommu.definePmpRegs(0x%" PRIx64 "ull, %uu, 0x%" PRIx64 "ull, %uu);\n", pmpcfgAddr, pmpcfgCount, pmpaddrAddr, pmpaddrCount);
      return iommu_.definePmpRegs(pmpcfgAddr, pmpcfgCount, pmpaddrAddr, pmpaddrCount);
    }

    bool definePmaRegs(uint64_t pmacfgAddr, unsigned pmacfgCount)
    {
      fprintf(fp2_, "iommu.definePmaRegs(0x%" PRIx64 "ull, %uu);\n", pmacfgAddr, pmacfgCount);
      return iommu_.definePmaRegs(pmacfgAddr, pmacfgCount);
    }

  private:
    Iommu iommu_;
    FILE * fp1_ = nullptr;
    FILE * fp2_ = nullptr;
  };

}
