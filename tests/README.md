# Tests

Each subdirectory is a test, with a Makefile whose `check` target builds
and runs it, failing if the test fails. Run them all with:

```sh
make -C tests check
```

That runs every test, even after a failure, then lists the ones that
failed. CI runs it too (`tests-job` in `.gitlab-ci.yml`).

Tests that run under whisper use the whisper built in this tree, and build
with a RISC-V gcc (default `riscv64-unknown-linux-gnu-`, any bare-metal
toolchain works as they don't use a libc). Override them with, eg:

```sh
make -C tests check WHISPER=$PWD/build-$(uname -s)/whisper TOOLCHAIN=riscv64-unknown-elf-
```

`WHISPER` must be an absolute path, as each test runs in its own
directory.

To add a test, create a subdirectory with a Makefile providing `check` and
`clean` targets.

| Test | Checks |
|------|--------|
| `aia-vs-no-imsic` | That VS-mode and VU-mode accesses to `sireg*`, `stopei`, `vsireg` and `vstopei` raise the virtual-instruction exception the AIA specification gives, and HS-mode accesses to `vsireg*` and `vstopei` the illegal-instruction exception, with and without an IMSIC and Smstateen, in RV64 and RV32; and that HS-mode `sireg` reaches the supervisor-level `iprio` array. |
| `amo-misal-priority` | That a misaligned AMO within a misaligned atomicity granule completes, and that a misaligned AMO or SC to an unmapped page takes the page fault and not an access fault, with the default `misaligned_has_priority`. |
| `clear-tinst-on-amo` | That `clear_tinst_on_amo` makes a faulting AMO (amoadd, amoswap, amocas) write zero to MTINST while LR/SC keep the transformed instruction, and that without the tag all five write the transformed instruction. |
| `hfence-vvma-vmid` | That `hfence.vvma` with rs1 and rs2 both not x0 applies only to the VMID in hgatp: it leaves a cached VS-stage translation of another VMID alone (as does the rs2 = x0 form), and drops it when run under the same VMID (RVTOOLS-5374). |
| `imsic-claim-race` | A host program racing IMSIC MSI writes against claims, on the IMSIC model directly. `make tsan` builds it with ThreadSanitizer. |
| `imsic-csr-race` | That `mtopei`/`mireg` CSR accesses are atomic with respect to MSIs from another hart. |
| `interrupt-generator` | That the simple interrupt generator's registers raise and lower MIP and HGEIP bits and take access faults like the Sail model's, in RV64 and RV32, with and without H. |
| `mcm-cmo-partial-drain` | That a cbo.flush is not ordered against the undrained bytes of an older store that are in another line: a store split at a memory type boundary whose cacheable half has drained (and whose non-cacheable half is still in flight), or a vector store with elements still in flight in another line, must not fail PPO rule 1 against a flush of the line of the drained part. A vector store with undrained bytes in that line must still fail. |
| `mcm-sc-bypass-order` | That a store-conditional to cacheable memory is judged by the reservation held at its merge-buffer bypass: a write by another hart ordered after the bypass does not fail the SC, and one ordered before it does. |
| `mcm-size0-bypass` | That a size-0 cacheable bypass (a `cbo.flush`) does not allocate the line in the MCM data cache model: a later non-cacheable store followed by an `mdfetch`/`mdwriteback` of the line must not be overwritten by a stale model line. |
| `mcm-self-alias-page-split` | That the memory consistency checks accept a page-crossing load whose two virtual pages map to the same physical page, with a store that depends on it forwarding to a later load (PPO rule 12). |
| `multihart-time` | That all harts see one consistent time CSR. |
| `pbmt-io-fetch` | That an instruction fetch from a PBMT=IO page is performed by default, and takes an instruction access fault, also for a page-crossing instruction whose second half is in the IO page, with the memmap tag `fetch_from_io_pbmt_access_fault`. |
| `smcdeleg-cde-menvcfgh` | That setting menvcfg.CDE enables `scountinhibit`, in RV64 through menvcfg and in RV32 through menvcfgh: no trap from S-mode, a virtual-instruction exception from VS-mode (whisper issue 242). |
| `smcdeleg-window` | That M-mode accesses to counter state through `sireg*` (Smcdeleg) act as accesses to the counter registers, in RV64 and RV32, with and without an IMSIC. |
| `trigger-match-config` | That with `trigger_unreadable_inst_size` 2 an execute trigger on pc + 2 does not match an instruction whose first halfword cannot be fetched (the fetch takes the access fault), while a readable first halfword still gives the size; and that `trigger_supported_matches` turns a `tdata1` write of a match value it leaves out into 0. |
| `vclmul-vx-rv32` | That on RV32 with SEW=64 `vclmul.vx` and `vclmulh.vx` zero-extend the scalar operand rs1 (Zvbc), not sign-extend it: rs1 = 0x80000000 and vs2[0] = 2 give 0x0000000100000000 and 0 (GitHub issue #448). |
| `zve32x-sew` | That with Zve32x or Zve32f in the ISA string a vsetvli with SEW=64 sets vill, and that it does not when Zve64x, Zve64f or Zve64d is also present. |
