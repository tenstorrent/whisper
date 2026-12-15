// Check that the IOMMU PMP check covers the real size of the access: a 4-byte MSI write to
// the last word of a page that a PMP entry covers exactly must be allowed, while an 8-byte
// access to that word extends past the entry and must be denied.
#include "Iommu.hpp"
#include "MemoryModel.hpp"
#include <iostream>

using namespace TT_IOMMU;

static bool check(const char* what, bool ok)
{
  std::cout << (ok ? "[PASS] " : "[FAIL] ") << what << '\n';
  return ok;
}

int main()
{
  MemoryModel mem(16UL * 1024 * 1024);
  Iommu iommu(0x1000, 0x800, mem.size());
  iommu.setMemReadCb([&mem](uint64_t a, unsigned s, uint64_t& d, bool& c) { c = false; return mem.read(a, s, d); });
  iommu.setMemWriteCb([&mem](uint64_t a, unsigned s, uint64_t d) { return mem.write(a, s, d); });

  unsigned errors = 0;

  // PMP entry 0: NAPOT, RWX, covering exactly the 4 KiB page at page. Nothing else is mapped.
  constexpr uint64_t page = 0x100000;
  constexpr uint64_t pmpcfgAddr = 0x3000, pmpaddrAddr = 0x3100;
  bool defined = iommu.definePmpRegs(pmpcfgAddr, 2, pmpaddrAddr, 16);
  defined = defined and iommu.write(pmpaddrAddr, 8, (page >> 2) | 0x1ff);
  defined = defined and iommu.write(pmpcfgAddr, 8, 0x1f);
  if (not check("PMP configuration", defined))
    ++errors;

  uint64_t data = 0;
  bool corrupted = false;
  constexpr uint64_t lastWord = page + 0xffc;

  if (not check("4-byte write to last word of the PMP page is allowed", iommu.memWrite(lastWord, 4, false, 0x12345678)))
    ++errors;

  if (not check("4-byte read of last word of the PMP page is allowed", iommu.memRead(lastWord, 4, false, data, corrupted) and data == 0x12345678))
    ++errors;

  if (not check("8-byte write at last double word of the page is allowed", iommu.memWrite(page + 0xff8, 8, false, 1)))
    ++errors;

  if (not check("8-byte write crossing the end of the PMP page is denied", not iommu.memWrite(lastWord, 8, false, 1)))
    ++errors;

  if (not check("8-byte read crossing the end of the PMP page is denied", not iommu.memRead(lastWord, 8, false, data, corrupted)))
    ++errors;

  if (not check("4-byte write past the PMP page is denied", not iommu.memWrite(page + 0x1000, 4, false, 1)))
    ++errors;

  std::cout << (errors ? "FAILED\n" : "PASSED\n");
  return errors != 0;  // NOLINT(clang-analyzer-core.StackAddressEscape): PmaCache::owner_ is only compared, never dereferenced.
}
