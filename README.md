# Tests

# Table of Contents
[Introduction](#Introduction)

[Requirements](#Requirements)

[Compiling Whisper](#Compiling)

[Preparing Target Programs](#Preparing)

[Running Whisper](#Running)

[Debugging RISC-V Programs Using Gdb and Whisper](#Debugging)

[Configuring Whisper](#Configuring)

[Memory Consistency Checks](#Consistency)

[Running the RISC-V Architectural Tests](#ArchTests)

[Enabling Code Coverage](#Coverage)

[Python Support](#Python)

[Limitations](#Limitations)

[Supported Extensions](#Supported)


<a name="Introduction"/>

# Introduction

Whisper is a RISC-V instruction set simulator (ISS) initially developed for the
verification of the Swerv collection of micro-controllers. It allows the user to
run RISC-V code without RISC-V hardware. It has an interactive mode where the user
can single step the target RISC-V code and inspect/modify the RISC-V registers or
the simulated system memory. It can also run in lock step with a Verilog
simulator serving as a "golden model" against which an implementation is checked
after each instruction of a test program.

<a name="Requirements"/>

# Requirements

To use Whisper, you would need to download its source code, compile
it, prepare some target test program, compile the test program to
RISC-V binary code and then run the RISC-V binary within the Whisper
simulator. In particular you would need:

1. A Linux machine to host the RISC-V tool-chain and Whisper.

2. The RISC-V tool-chain which contains a cross-compiler to compile
   C/C++ code to RISC-V binary. This can be installed on most Linux
   distributions using your distros package manager (apt, dnf, pacman
   etc.). Otherwise it can be built from the upstream source code.

   Ubuntu
   ```shell
   $ sudo apt install gcc-riscv64-unknown-elf
   ```

   Arch
   ```shell
   $ sudo pacman -Syu riscv64-elf-gcc
   ```

3. The Whisper source code which can be downloaded from 
   [github.](https://github.com/tenstorrent/SweRV-ISS)

4. The g++ compiler version 13 or higher to compile Whisper. The g++
   compiler can be installed from a Linux distribution. Alternatively,
   the source code can be downloaded from
   [gnu.org/software/gcc.](https://www.gnu.org/software/gcc)

5. The boost library version 1.75 or higher compiled with c++-20.
   Boost source can be downloaded from
   [boost.org.](https://www.boost.org)

6. Optional: to use lz4-compression, install the the lz4 library
   and header file:
   ```shell
   $ sudo apt install liblz4-dev
   ```

7. Optional: to allow simulated programs to have graphical output (frame-buffer),
   install the vncserver library and header files:
   ```shell
   $ sudo apt install libvncserver-dev
   ```

<a name="Compiling"/>

# Compiling Whisper

On a Unix system, in the whisper directory, do the following:
```
    make BOOST_DIR=x 
```
where x is the path to your boost library installation.

# Options

There are various Makefile options that can be used.

+ `SOFT_FLOAT=1` to use the soft-float library for RISC-V floating point operations.
+ `PCI=1` to build the PCI library.
+ `TRACE_READER=1` to build the trace reader library.
+ `MEM_CALLBACKS=1` to use the sparse memory model.
+ `FAST_SLOPPY=1` to enable faster (but not compliant) execution.
+ `LZ4_COMPRESS=1` to enable loading LZ4 files.
+ `REMOTE_FRAME_BUFFER=1` to enable graphics frame buffer.

By default, SOFT_FLOAT, PCI, TRACE_READER, MEM_CALLBACKS, and LZ4_COMPRSS are
set to 1.


<a name="Preparing"/>

# Preparing Target Programs

Standalone C/assembly programs not requiring operating system support (such programs
cannot do any I/O) should be compiled as follows:
```
    $ riscv32-unknown-elf-gcc -mabi=ilp32 -march=rv32imc -static -O3 -nostdlib -o test1 test1.c
```

The key switch in the above compilation command is "-nostdlib" which
prevents the compiler from linking-in the standard C library.

Note that without the standard C library, there is no "_start"
symbol. The linker will complain that the start symbol is missing and
will use another symbol as the default start address of the
program. The user can always override that start address (program
counter at the beginning of the simulation) by using the --startpc
command line option.

Also note that without an operating system, the simulator does not
know when the program finishes. It will execute instructions
indefinitely. Consider the following test program:
```
    int
    main(int argc, char* argv[])
    {
      int x = 1;
      int y = 2;
      int z = x + y;
      return z;
    }
```

The simulator will start execution at the ELF file entry point
(address corresponding to main) and will return to address 0 (initial
value of return address register) when the instruction corresponding
to "return z" is executed. This will most likely cause an illegal
instruction exception and given that no trap handlers are loaded into
the memory, it will cause an infinite loop of illegal traps. To avoid
this, simple stand-alone no-operating-system programs should define a
global 32-bit integer named "tohost" and should write to that location
at the end of the program. This signals the simulator to terminate the
program.

Here's a modified version of the above program that stops once main is done:
```
    #include <stdint.h>

    volatile uint32_t tohost = 0;
    
    int
    main(int argc, char* argv[])
    {
      int x = 1;
      int y = 2;
      int z = x + y;
      return z;
    }
    
    void _start()
    {
      main(0, 0);
      tohost = 1;
    }
```
And here's how to compile and run the above program
```
    $ riscv32-unknown-elf-gcc -mabi=ilp32 -march=rv32g -nostdlib -g -o test2 test2.c
    $ whisper test2
```
If no global variable named "tohost" is written by the program, the simulator will stop on
its own if a sequence of 8 consecutive illegal instructions is encountered.

If the above program is compiled for RV64, it will crash with 8 consecutive illegal
instructions. The reason is that the generated code will attempt to push data on the stack
and the default stack pointer value is 0. Pushing on the stack will make the stack pointer
a very large number that exceeds memory size (default is 4GB) which will trigger an access
fault and, without an exception handler, will result in a cascade of illegal instruction
exceptions. To fix that, run the RV64 version of the test2 binary under whisper with
"--setreg sp=0xf0000000" which initializes the stack pointer to an address within the
default memory address range:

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
    $ riscv32-unknown-elf-gcc -mabi=ilp32 -march=rv32g -static -O3 -o test3 test3.c
    $ whisper --newlib test3
```
Note that in this case the simulator will intercept the exit system
call invoked by the C library code and terminate the program
accordingly. There is no need for the "tohost" mechanism.

It is also possible to get rudimentary io support by using the --semihosting
command-line option and using semi-hosting code sequences. See
[semi-hosting.](https://github.com/tenstorrent/SweRV-ISS) for details.

<a name="Running"/>

# Running Whisper

Running whisper with -h or --help will print a brief description of all the
command line options. To run a RISC-V program, prog, in whisper, one would
issue the Linux command:
```
    whisper prog
```
which will run the program until it writes to the "tohost" location.

A program compiled with the newlib C library need not have a "tohost"
location. Such a program will run until it calls exit. Such a program
would be run as follows:
```
    whisper --newlib prog
```

## Command Line Options

The following is a brief description of the command line options:

    --help      
       Produce help message.

    --log
       Enable tracing to standard output of executed instructions.

    --xlen len
       Specify register width (32 or 64), defaults to 32.

    --isa string
       Select the RISC-V extensions to enable. The currently supported options are
       a (atomic), c (compressed instructions), d (double precision fp),
       f (single precision fp), i (base integer), m (multiply divide),
       s (supervisor mode), u (user mode), and v). By default, only i, m and
       c are enabled. Canonical ISA strings with versioned extension are supported.
       Examples: --isa imacf, --isa rv32i2p0_m2p0_f2p0_v1p0_zfh0p1

    --target program
       Specify target program (ELF file) to load into simulated memory. In newlib
       emulations mode, program options may follow program name.

    --hex file
       Hexadecimal file to load into simulator memory.

    --logfile file
       Enable tracing to given file of executed instructions.

    --csv
       Use CSV (comma separated values) format for the trace log file produced
       by the --logfile option. The first output line contains the headers of
       the columns in the rest of the log file. Each executed instruction results
       in a row that includes the PC, opcode, changed registers,
       changed memory locations, ... Fields are separated by commas. Multiple
       values within a field are separated by semicolons.

    --consoleoutfile file
       Redirect console output to given file.

    --commandlog file
       Enable logging of interactive/socket commands to the given file.

    --startpc address
       Set program entry point to the given address (in hex notation with a 0x prefix).
       If not specified, use the ELF file entry point.

    --endpc address
       Set stop program counter to the given address (in hex notation with a 0x 
       prefix). Simulator will stop once instruction at the stop program counter
       is executed. If not specified, use the ELF file _finish symbol.

    --tohost address
       Memory address to which a write stops the simulator (in hex with 0x prefix).

    --consoleio address
       Memory address corresponding to console io (in hex with 0x prefix).
       Reading/writing a byte (using lb/sb instruction) from given address
       reads/writes a byte from the console.

    --maxinst limit
       Limit executed instruction count to arg. With a leading plus sign
       interpret the count as relative to the loaded (from a snapshot)
       instruction count. By default, exit with a code of zero when the
       specified limit is reached. Affixing the number with ":f" will result in
       a non-zero exit code.  Example: --maxinst 100000:f

    --interactive
       After loading any target file into memory, the simulator enters interactive
       mode.

    --triggers
       Enable debug triggers (triggers are automatically enabled in interactive and
       server modes).

    --counters
       Enable performance counters.

    --gdb
       Run in gdb mode enabling remote debugging from gdb.

    --profileinst file
       Report executed instruction frequencies to the given file.

    --setreg spec ...
       Initialize registers. Example --setreg x1=4 x2=0xff

    --configfile file
       Configuration file (JSON file defining system features).

    --snapshotdir path
       Directory prefix for saving snapshots: Snapshots (see --sanpshotperiod)
       are placed in sub-directories of the given path. Default: "snapshot".

    --snapshotperiod n
       Snapshot period: Save a snapshot every n instructions putting data in
       directory specified by --snapshotdir.

    --loadfrom path
       Snapshot directory from which to restore a previously saved (snapshot)
       state.
    
    --snapcompressiontype [lz4 | gzip]
      Specify which compression scheme to use to store the snapshot. 
      If the flag is absent, gzip is used by default.

    --snapdecompressiontype [lz4 | gzip]
      Specify which decompression scheme to use to load the snapshot. 
      If the flag is absent, gzip is used by default.

    --newlib
       Emulate limited emulation of newlib system calls. Done automatically 
       if newlib symbols are detected in the target ELF file.

    --linux 
       Emulate limited emulation of Linux system calls. Done automatically 
       if Linux symbols are detected in the target ELF file.

    --raw
       Bare metal mode: Disable emulation of Linux/newlib system call emulation
       even if Linux/newlib symbols detected in the target ELF file.

    --stdout path
       Redirect the standard output of the newlib/Linux target program to the
       file specified by the given path.

    --stderr path
       Redirect the standard error of the newlib/Linux target program to the
       file specified by the given path.

    --alarm period
       External interrupt period in micro-seconds: Convert period to an instruction
       count, n, assuming a 1ghz clock, and set to 1 the timer bit of the MIP
       CSR every n instructions. The timer bit of MIP is automatically cleared if
       the interrupt is actually taken (interrupts enabled in MSTATUS and timer
       bit set in MIE CSR). No-op if n is zero.

    --abinames
       Use ABI register names (e.g. sp instead of x2) in instruction disassembly.

    --verbose
       Produce additional messages.

    --version 
       Print version.


## Interactive Mode

Whisper is started in interactive mode using the "--interactive" command line option.
Here's are some examples:
```
    $ whisper --interactive
    $ whisper --interactive test1
```
In the second example, the program test1 is first loaded into the
simulated memory.  In interactive mode the user can issue commands to
control the execution of the target program and to set/examine the
registers and memory location of the simulated system. The help command
will produce a list of all available interactive commands. The "help x"
command will produce information about command x.

Here's the output of the "help" command:

    The arguments hart=<id> and.or time=<tine> may be used with any command
    to select a hart and specify event time (relevant to memory model)
    They persist until explicitly changed.
    
    help [<command>]
      Print help for given command or for all commands if no command given.
    
    run
      Run till interrupted.
    
    until <address>
      Run until address or interrupted.
    
    step [<n>]
      Execute n instructions (1 if n is missing).
    
    peek <res> <addr>
      Print value of resource res (one of r, f, c, v, m) and address addr.
      For memory (m) up to 2 addresses may be provided to define a range
      of memory locations to be printed; also, an optional file name after
      the two addresses writes the command output to that file.
      examples: peek r x1   peek c mtval   peek m 0x4096
                peek m 0x10 0x40 out
    
    peek pc
      Print value of the program counter.
    
    peek all
      Print value of all non-memory resources
    
    poke res addr value
      Set value of resource res (one of r, c or m) and address addr
      Examples: poke r x1 0xff  poke c 0x4096 0xabcd
    
    disass opcode <code> <code> ...
      Disassemble opcodes. Example: disass opcode 0x3b 0x8082
    
    disass function <name>
      Disassemble function with given name. Example: disas func main
    
    disass <addr1> <addr2>>
      Disassemble memory locations between addr1 and addr2.
    
    elf file
      Load elf file into simulated memory.
    
    hex file
      Load hex file into simulated memory.
    
    replay_file file
      Open command file for replay.
    
    replay n
      Execute the next n commands in the replay file or all the
      remaining commands if n is missing.
    
    replay step n
      Execute consecutive commands from the replay file until n
      step commands are executed or the file is exhausted
    
    reset [<reset_pc>]
      Reset hart.  If reset_pc is given, then change the reset program
      counter to the given reset_pc before resetting the hart.
    
    symbols
      List all the symbols in the loaded ELF file(s).
    
    pagetable
      Print the entries of the address translation table.
    
    nmi [<cause-number>]
      Post a non-maskable interrupt with a given cause number (default 0).
    
    mread tag addr size data i|e
      Perform a memory model (out of order) read for load/amo instruction with
      given tag. Data is the RTL data to be compared with whisper data
      when instruction is later retired. The whisper data is obtained
      forwarding from preceding instructions if 'i' is present; otherwise,
      it is obtained from memory.
    
    mbwrite addr data
      Perform a memory model merge-buffer-write for given address. Given
      data (hexadecimal string) is from a different model (RTL) and is compared
      to whisper data. Addr should be a multiple of cache-line size. If hex
      string is smaller than twice the cache-line size, it will be padded with
      zeros on the most significant side.
    
    mbbypass tag addr size data
      Perform a memory write operation bypassing the merge buffer. Given
      data (hexadecimal string) is from a different model (RTL) and is compared
      to whisper data.
    
    pmp [<address>]
      Print the pmp map (all) or for a matching address
    
    pma [<address>]
      Print the pma map (all) or for a matching address
    
    translate <va> [<permission> [<privilege>]]
      Translate given virtual address <va> to a physical address assuming given
      permission (defaults to read) and privilege mode (defaults to user)
      Allowed permission: r for read, w for write, or x for execute.
      Allowed privilege: u to user or s for supervisor
    
    quit
      Terminate the simulator
        

## Newlib Emulation

Whisper will emulate the newlib open, close, read, write, brk and exit
system calls. This allows simple programs to run and use the newlib C-library
functions such as printf, fopen, fread, fwrite, fclose, malloc,
free and exit. Here an example of running a program with limited
C-library support:
```
    $ whisper --newlib test3
```
And here is an example of passing the command line arguments arg1 and arg2
to the to the target program test3:
```
    $ whisper --newlib "test3 arg1 arg2"
```
And examples of passing command line switches to a target program
that requires them:
```
    $ whisper --newlib "test4 -opt1 val1 -opt2"
    $ whisper --newlib --target "test4 -opt1 val1 -opt2"
```

<a name="Debugging"/>

# Debugging RISC-V Programs Using Gdb and Whisper

With the --gdb option, whisper will follow the gdb remote debugging
protocol.  This allows the user to debug a RISC-V program using a
cross-compiled gdb and whisper.  For example, to debug a RISC-V program
named xyz on a Linux x86 machine, we would start the (cross-compiled)
RISC-V gdb as follows: 
```
    $ riscv-unknown-elf-gdb xyz
```
at the gdb prompt, we would connect to whisper by issuing a "target remote"
gdb command as follows:
```
    target remote | whisper --gdb xyz
```

<a name="Configuring"/>

# Configuring Whisper

A JSON configuration file may be specified on the command line using the
--configfile switch. Numeric parameters may be specified as integers or
as strings. For example, a core count of 4 may be specified as:
```
  "cores" : 4
```
or
```
  "cores" : "4"
```
If expressed as a string, a numeric value may be prefixed with 0x to
specify hexadecimal notation (JSON does not support hexadecimal notation
for integers).

The value of a Boolean parameters may be specified as an integer with 0
indicating false and non-zero indicating true. Alternatively it may
be specified using the strings "false", "False", "true", or "True".

Command line options override settings in the configuration file.

C++ style comments are ignored when the file is parsed.

Here is a sample configuration file:
```
    {
        "isa" : "rv32imafd_zfh_zba_zbb_zbc_sbs",
        "abi_names" : "true",
    
        "csr" : {
            "misa" : {
                "reset-comment" : "imabfv",
                "reset" : "0x40201123",
                "mask-comment" : "Misa is not writable by CSR instructions",
                "mask" : "0x0"
             },
             "mstatus" : {
                "mstatus-comment" : "Hardwired to zero except for FS, VS, and SD.",
                "reset" : "0x80006600",
                "mask" : "0x0",
                "poke_mask" : "0x0"
             }
        }
    }
```

A schema for the JSON config file is located in the configuration folder.
It can be used for code completion and validation by adding the following to a config file:
```
"$schema": "<path to this repository>/configuration/config_schema.json",
```

## Configuration parameters

### cores
Number of cores in simulated system. Default is 1.

### harts
Number of harts per core. Default is 1.

### core_hart_id_offset
Stride, s, between the value of MHARTID CSR of the first hart in one core and that of the
first hart in the next core. Default is c*h where c and h are the number of cores and the
number of harts per core respectively.  For example, if s/c/h are 7/2/3 then the values of
MMHARTID CSRs in the system will be: 0 1 2   7 8 9.


### isa
Enable instruction set architecture (isa) features.
Example:
```
   "isa" : "rv32imaf"
```

### memmap
Object defining memory organization. Fields of memmap:
* size: Field defining physical memory size
* page_size: Field defining page size
* pma: Array of entries defining physical memory attributes.
Each entry is an object with a "low" and "high" addresses and an
"attribs" array defining the physical memory attributes.

Example:
```
    "memmap" : { "size" : "0x100000000", "page_size" : 4096,
        "pma" : [
            {
                "low" : "0x80000000",  "high" : "0x801fffff",
                "attribs" : [ "read", "write", "exec", "amo", "rsrv", "idempotent" ]
            },
            {
                "low" : "0x0",  "high" : "0xffffffff",
                "attribs" : [ "read", "write", "amo", "rsrv", "idempotent" ]
            }
        ]
    }
```

List of of attributes: read, write, exec, amo, rsrv, idempotent, amoswap, amological,
amoother, msial_ok, amoarithmetic, misal_accf_ault, and mag16. Mag16 sets the msialigned
atomic granule of the region to 16.

The regions that PMACFG CSRs define get no misaligned atomic granule, so every misaligned
atomic in them faults. The memmap tag "pmacfg_misal_atomic_granule" gives the cacheable ones a
granule: with a value of 16 an atomic whose bytes stay in one naturally aligned 16-byte block
completes, and one that crosses such a block faults. IO and non-cacheable regions are not
affected. The value must be 0 (the default, no granule) or a power of 2 no larger than 64.

```
    "memmap" : {
        "pmacfg_misal_atomic_granule" : 16
    }
```
       
### memory_initialization_mode

Memory intialization mode for the sparse memory model. A valid mode is one of "zero",
"address", or "salt". Default is "zero". When a page is allocated by the sparse memory
model, it is initialized according to the given mode as follows:

* zero: page is intialized with zero bytes.

* address: each byte of the page is initialized with the least significant eight bits
  of the corresponding byte address.

* salt: each byte of the page is initialized with hashed value of the byte address
  combined with a salt value. The default salt value is zero. The salt value can
  be specified by appending a colon to the salt tag followed by a number. Example
  ``` "memory_initialization_mode" : "salt:0xabc123"```

### num_mmode_perf_regs
Number of implemented performance counters. If specified number is n,
then CSRs (counters) mhpmcounter3 to mhpmcounter3+n-1 are implemented
and the remaining counters are hardwired to zero. Same for the
mhpmevent CSRs.

### mmode_perf_event_map
Map event names modeled by Whisper to event numbers. Assigning an
event number to an MHPMEVENT CSR, will cause the corresponding
MHPMCOUNTER CSR to count whenver the event occurs and the counter
is enabled. Example:
```
  "mmode_perf_event_map" : {
    "Load"  : 14,
    "Store" : 15
  }
```
In the above example, assigning 14 to MHPMEVENT4 will cause MHPPMCOUNTER4 to be
incremented everytime a load instruction is retired assuming that counter is not
inhibited from counting.

Here are the supported events in Whisper:

| Name              |  Event                                                      |
| ----------------  |-------------------------------------------------------------|
| InstCommited      | retired instruction                                         |
| Inst16Commited    | retired compressed instruction                              |
| Inst32Commited    | retired full (32-bits) instrucion                           |
| InstAligned       | retired word-aligned instruction                            |
| MultDiv           | retired M extension instruction                             |
| Load              | retired scalar load instruction                             |
| Store             | retired scalar store instruction                            |
| MisalignedLoad    | retired scalar load with misaligned data address            |
| MisalignedStore   | retired scalar store with misaligned data address           |
| Alu               | retired Arithmetic (non load-store) I extension instruction |
| Csr               | retired CSR instruction                                     |
| Ebreak            | retired ebreak instruction                                  |
| Ecall             | retired call instruction                                    |
| Fence             | retired fence instruction                                   |
| Fencei            | retired fence.i instruction                                 |
| Mret              | retired mret instruction                                    |
| Branch            | retired branch instruction                                  |
| BranchTaken       | retired taken branch (includes jump) instruction            |
| CondBranch        | retired conditional branch instruction                      |
| DirectBranch      | retired jump instruction                                    |
| IndirectBranch    | retired jump to register instruction                        |
| Return            | retired return instruction                                  |
| Call              | retired call instruction                                    |
| Fp                | retired floating point instruction                          |
| Atomic            | retired amo instruction (excludes lr and sc)                |
| Lr                | retired load reserve instruction                            |
| Sc                | retired store conditional instruction                       |
| Bitmanip          | retired B extension instruction                             |
| FpHalf            | retired scalar half-precision FP instuction                 |
| FpSingle          | retired scalar single-precision FP instuction               |
| FpDouble          | retired scalar double-precision FP instuction               |
| Vector            | retired vector instruction                                  |
| VectorLoad        | retired vector load instruction                             |
| VectorStore       | retired vector store instruction                            |
| Exception         | instruction trapped due to an exception                     |
| Interrupt         | instruction trapped due to an interrupt                     |
| TimerInterrupt    | instruction trapped due a timer interrupt                   |
| ExternalInterrupt | instruction trapped due an external interrupt               |

###  perf_count_atomic_load_store
When true, the lr/sc instructions will be counted as load/store 
by the performance counters.

### perf_count_fp_load_store
When true, the floating point load/store instructions will be counted
as load/store by the performance counters.

### perf_count_fp_load_store_as_fp
When true, the floating point load/store instructions will be counted
as floating-ppoint instruction by the performance counters. Default is false.

### perf_count_vec_load_store_as_vec
When true, the vector load/store instructions will be counted
as vector instruction by the performance counters. Default is false.

###  abi_names
If set to true then registers are identified by their ABI names in the
log file (e.g. ra instead of x1).

###  trace_ptw
If set to true then page table walk information is emitted to the log file.

###  reservation_bytes
Defines the size of a lr.w/lr.d reservation (default is 4 for RV32 and 8 for RV64).

###  enable_misaligned_data
If set to false then a misaligned data access by a load/store
instructions will trigger an exception.

###  misaligned_has_priority
When true, makes misaligned data exceptions have priority over page and access
fault exceptions. Default is true.

###  csr_config_masks_override_default
When true, the `mask` and `poke_mask` values defined in the `csr` section of the
configuration file override the default masks that Whisper derives from the ISA string
(e.g. the MSTATUS bits that depend on extensions such as Smdbltrp/Ssdbltrp, and the
read-only-zero MSTATUS.SUM/MXR/TVM of a core that only supports Bare translation).
The configuration file must then define every bit that is writable, including the ones
an enabled extension adds (e.g. MSTATUS.MDT and MSTATUS.SDT). When false, the default
masks override the ones of the configuration file for those bits. Both `mask` and
`poke_mask` must be given: with this tag set, a `mask` without a `poke_mask` leaves
MSTATUS.SUM/MXR/TVM read-only zero. Default is false.

###  no_ptes_in_io_regions
When true, a page table walk that reads a page table entry (PTE) located in an IO
region (as defined by the PMAs) fails with an access fault. When false, PTEs in IO
regions are read normally. Default is false.

###  no_ptes_in_nc_regions
When true, a page table walk that reads a page table entry (PTE) located in a
non-cacheable (NC) region (as defined by the PMAs, after PBMT override) fails with an
access fault. IO regions are non-cacheable and are therefore also covered. When false,
PTEs in NC regions are read normally. Default is false. Note that an A/D-bit update
of a PTE in an NC or IO region always fails, independent of this tag.

###  misal_on_cacheability_cross
When true, a load, store or AMO that crosses a page boundary into a page with
different cacheability (cacheable vs. non-cacheable, after PBMT override) takes a
load/store address-misaligned exception. For vector instructions this is applied per
element access, and only for active (unmasked) elements. Default is false.

###  misal_on_nc_line_cross
When true, a non-cacheable load, store or AMO that crosses a cache line boundary
takes a load/store address-misaligned exception. The line size is the one set with the
cache line size option (64 by default). Default is false.

###  page_fault_on_first_access
When true, makes first access to a page table entry trigger a page fault.
Default is true.

###  tlb_entries
Defines the number of translation look-aside buffer entries. Default is 32.

### clear_mprv_on_ret
When true (default), makes the mret/sret instruction clear the mprv bit in
the mstatus/status CSR.

### clear_mtval_on_illegal_instruction
When true, causes the illegal instruction exception to clear the mtval CSR.
Default is false.

### clear_mtval_on_ebreak
When true, causes the ebreak instruction exception to clear the mtval CSR.
Default is false.

### clear_tinst_on_amo
When true, clear the MTINST/HTINST CSR when an AMO (Zaamo, Zacas including amocas.[wdq],
Zabha) instruction encounters an exception. Implicit-access guest-page faults still
report the pseudoinstruction. Load-acquire/store-release (Zalasr) instructions always
clear it. Default is false.

### clear_tinst_on_cbo_flush
When true, clear the MTINST/STINST CSR when a cbo.flush entouters an exception.

### clear_tinst_on_cbo_inval
When true, clear the MTINST/STINST CSR when a cbo.inval entouters an exception.

### align_cbo_address
When true (default), align to a cache line boundary the effective address of a cbo/cmo
instruction before doing address translation: In case of an exception the reported value
in MTVAL/STVAL will be the aligned address. When false, the effective address is used
as is.

### cancel_lr_on_trap
When true, causes reservations to be canceled on traps. Default is false.

### debug_park_loop
Defines the address of the entry point of the debug mode park loop (also know as the debug
mode program buffer). Whisper will jump to this address upon entering debug mode if this
address is not an all ones bit pattern. If not all ones, the specified address must be a
multiple of 4. Default: all ones bit pattern.

### debug_park_loop_bytes
Defines the size of the debug park loop program in bytes. The size must be a multiple of
4 between 0 and 64.  Default is 64.

### debug_module_address_range
Defines the address range of the debug module. The value is an array of 2 addresses
specifying the start and end address of the range respectively where the end is exclusive.
The default is [0, 0] implying no debug module. Load/store addresses in this range
are exepmt from PMA/PMP checking when the hart is in debug mode and is executing
from the program buffer.

### debug_trap_address
Defines the address of the debug mode exception handler.  Whisper will
jump to this address upon encountering an exception in debug mode if
this address is not an all ones bit pattern. Default: all ones bit
pattern.

### debug_mode_xret_illegal
When true, the mret, sret, mnret, mipopret and sipopret instructions raise
an illegal instruction exception in debug mode. Default is false, which
executes them as in machine mode. The debug spec leaves their behavior in
debug mode unspecified.

### fs_dirty_without_flags
When true, an executed instruction that may set floating point exception flags
marks the floating point state (MSTATUS.FS, and VSSTATUS.FS in virtual mode)
dirty even if it sets no flag: the floating point compare instructions, the
floating point to integer conversions, and every vector floating point
instruction except the sign injections, vfmerge/vfmv, vfclass and the slide1
instructions. Every other instruction that can set a flag writes a floating
point register, which already marks the state dirty. The privileged spec allows
an instruction that does not modify the state to make it dirty. Default is
false: such an instruction marks the state dirty only if it sets a flag.

###  physical_memory_protection_grain
Defines the physical memory protection (PMP) grain size in bytes. This must be a
power of 2 and be greater than 2. The G value is log base 2 of the size minus 2.
The default size is 4 (implying a PMP G of 0).

###  guest_interrupt_count
Defines the maximum number of guest external interrupt count (GEILEN).
Default is zero.

### nop_ireg_on_oob_iselect
When true, accessing an *ireg* CSR (`mireg`/`sireg`/`vsireg`, including
windows 2-6) while the corresponding *iselect* (`miselect`/`siselect`/`vsiselect`)
holds an unimplemented or out-of-bounds index is a no-op: reads yield zero and
writes are ignored. Default is false, which raises an illegal (or virtual)
instruction exception as recommended by the Smcsrind/AIA specs (the spec
otherwise leaves this case unspecified).

### coherent_icache
When true (default is false), mark the instruction cache as coherent in which case the
fence.i instruction will stop clearing it. This is relevant for MCM and has no effect when
MCM is not active. The value can be changed at run time by poking the special resource
`coherenticache` (interactive: `poke s coherenticache <0|1>`; server: special resource
`CoherentIcache`).

###  csr

The CSR configuration is a map where each key is a CSR name and the corresponding value is
an object with the following fields: "number", "reset", "mask", "poke_mask", "exists", and
"trap_in_virtual_mode". Set "exists" to "false" to mark a non implemented CSR (read/write
instructions to such a CSR will trigger illegal instruction exception). Set "mask" to the
write mask of the CSR (zero bits correspond to bits that will be preserved by write
instructions). Set "reset" to reset value of the CSR. The "number" fields should be used
to define the number (address) of a non-standard CSR. The poke_mask should be used for the
rare cases where poke operation may modify some bits that are not modifiable by CSR write
instructions.

The "trap_in_virtual_mode" field applies to custom (non-standard) CSRs
only; using it with a standard CSR is a configuration error. Its value
is either "illegal" or "virtual". When set to "illegal", any CSR
instruction accessing the CSR in virtual mode (VS or VU) raises an
illegal instruction exception. When set to "virtual", such an access
raises a virtual instruction exception. The Smstateen C bit (bit 0)
takes priority over this field: if mstateen0.C is 0, the access raises
an illegal instruction exception; otherwise, if hstateen0.C (or, in
VU mode, sstateen0.C) is 0, the access raises a virtual instruction
exception. This field takes priority over all other CSR access checks.
Without this field, virtual mode accesses to the CSR follow the normal
privilege rules. Example:
```
     "csr" : {
         "mycsr" : { "number" : "0x5c0", "trap_in_virtual_mode" : "virtual" }
      }
```

The "virtual_counterpart" field maps a custom CSR to another custom CSR
when accessed in virtual mode (V=1), similar to the way SEPC maps to
VSEPC. Its value is the name of the target CSR which must be marked
with "is_h_extension" set to true; the mapped CSR must not be so
marked. CSR instructions executed in VS or VU mode that name the mapped
CSR read/write the target instead. The privilege check uses the mapped
CSR (e.g. a user-level CSR remains accessible in VU mode even if its
target is a supervisor-level CSR). Direct access to the target from VS
or VU mode raises a virtual instruction exception (it is a hypervisor
CSR). Example:
```
     "csr" : {
         "myucsr"  : { "number" : "0x8c1", "virtual_counterpart" : "myvucsr" },
         "myvucsr" : { "number" : "0x8c0", "is_h_extension" : true, "privilege_mode" : "s" }
      }
```

For CSRs with shared base name and different integer suffixes
(e.g. pmpaddr0, pmpaddr1, ...), the configurations may be defined
for each CSR or a common configuration may be defined
with a range attribute. Example:
```
     "csr" : {
         "pmpaddr0" : { "mask" : "0xffffffff" },
         "pmpaddr" : { "exists" : "false",  "range" : [1 , 63] }
      }
```

###  vector
The vector configuration is an object with the following fields:

* bytes_per_vec: vector size in bytes.

* min_bytes_per_elem: narrowest supported element size in bytes (default 1).

* max_bytes_per_elem: widest supported element size in bytes (no default).

* min_bytes_per_lmul: map of lmul to min-element-width-in bytes (default: no min).

* min_bytes_per_lmul: map of lmul to max-element-width-in bytes (default: no max).

* mask_agnostic_policy: "ones" or "undisturb" to set behavior of mask-agnostic
  instructions, default is "ones" which causes the bits of the masked off elements
  to be set to ones.

* tail_agnostic_policy: "ones" or "undisturb" to set behavior of tail-agnostic
  instructions, default is "ones" which causes the bits of the tail elements to be set to
  ones.

* agnostic_override_for_overlap: when true, instructions with destination source
  overlap and differing element widths will execute with mask agnostic and tail agnostic
  policies regardless of VTYPE as recommended by the spec. When false, such instructions
  will follow the mask/tail agnostic policies of VTYPE which is legal since a policy of
  preserve is compatible with a policy of agnostic. Default is true.

* trap_non_zero_vstart: causes non load-store vector instruction to trap on non-zero
  vstart, default is true.

* trap_out_of_bounds_vstart: causes vector instruction to trap on a vstart value that is
  out of bounds (greater or equal to vlmax), default is false.

* update_whole_mask: when true, and when VL is smaller than VLMAX, compute and update the
  destination mask register bits at indices VL to VLMAX-1 inclusive, as though they
  were body bits (normally these would be tail bits). This applies to mask-logical and
  mask-manipulation instructions.

* trap_invalid_vtype: when true, trap on invalid/unsupported vtype configurations, when
  false set vtype.vill instead.

* legalize_vsetvl_avl: when true, legalize VL to VLMAX if it would be greater than VLMAX
  after a vsetvl instruction.

* legalize_vsetvli_avl: when true, legalize VL to VLMAX if it would be greater than VLMAX
  after a vsetvli instruction.

* tt_fp_usum_tree_reduction: for each EEW, enables Tenstorrent tree reduction-style
  vfredusum/vfwredusum, default is false.

* fp_usum_nan_canonicalize: for each EEW, enables use of canonical NaN in
  vfredusum/vfwredusum result, default is false.

* fp_usum_no_active_elements_passthrough: for each EEW, vfredusum/vfwredusum with no active
  element write vs1[0] unchanged to vd[0] and raise no flags, default is false.

* fp_usum_256b_chunk_64b_fold: for each EEW, enables the 256-bit chunk, 64-bit fold
  summation order of tree-mode vfredusum/vfwredusum, default is false.

* dot_product_partition: for each EEW (only "e8" and "e16" have any effect, matching the
  Zvfqwdota8f/Zvfqwbdota8f and Zvfwdota16bf/Zvfwbdota16bf RVBNA floating-point dot-product
  extensions respectively), configures the RVBNA partition size ("n", a power of 2) and
  partition scheme ("scheme", only "linear" is currently supported) used to split a VLMAX-wide
  dot product into multiple independently-normalized partitions. Default (unset) is one
  partition (n = vlmax), i.e. today's un-partitioned behavior. Example:
  `"dot_product_partition": {"e8": {"n": 8, "scheme": "linear"}}`.

* partial_segment_load: partially commit the fields of a load segment encountering
  an exception/trigger-hit at a given index when true and commit no field in the case of
  an exception when false, default is false.

* partial_segment_store: partially commit the fields of a store segment encountering
  an exception/trigger-hit at a given index when true and commit no field in the case of
  an exception when false, default is false.

* partial_segment_update: same as setting both partial_semgent_load and partial_segment_store
  and has lower if either or both of them are present.

* always_mark_dirty: when true, an executed vector instruction with a vector register
  destination causes the vector state (MSTATUS.VS) to be marked dirty even if no element
  of the destination register is updated, default is false.

* always_mark_dirty_skip_vl_zero: when true and always_mark_dirty is also true, MSTATUS.VS
  is not marked dirty by a vector instruction executed with VL=0 that modifies no vector
  state, default is false.

* always_mark_dirty_covers_load: when true (default), always_mark_dirty applies to vector
  load instructions; otherwise, it does not.

* vmvr_ignore_vill: when true, vmvr instructions ignore the vtype.vill bit.

* log_masked_load: when true print to the log file the addresses of the masked off
  and tail elements of vector load instructions, the csv log marking each with an "m"
  suffix. When false (default), the non-csv log omits them, and the csv log prints a
  masked off element as a bare "m", which keeps the position of every element in the
  list, and omits the tail elements.

* log_masked_store: when true print to the log file the addresses of the masked off
  elements of vector store instructions, the csv log marking each with an "m" suffix.
  When false (default), the non-csv log omits them, and the csv log prints each as
  "m=0", which keeps the position of every element in the list and gives every element
  of a store a value.

* tt_clear_tval_vl_egs: when true, we clear the \*tval register if a vector cryptography
  instruction would fail the "vl is an integer multiple of EGS" constraint.

Example:
```
    "vector" : {
       "bytes_per_vec" : 16,
       "max_bytes_per_elem" : 8,
       "tail_agnositic_policy" : "undisturb",
       "mask_agnositic_policy" : "ones",
       "min_bytes_per_lmul" : { "m2" : 2, "m4" : 2 },
       "max_bytes_per_lmul" : { "mf8" : 4 },
       "tt_fp_usum_tree_reduction" : [ "e16", "e32", "e64" ]
    }
```

###  aclint
The advanced core local interrupt controller (aclint) configuration is an object with the following fields:
* base: base address of the memory area associated with the ACLINT.
* sw_offset: offset to software interrupt region within the ACLINT area).
* timer_offset: offset to timer within the ACLINT area.
* time_offset: offset to time-compare region within the ACLINT area).
* software_interrupt_on_reset: when set to true, write to software interrupt of core 0 on reset.
* deliver_interrupts: when set to true, deliver ACLINT interrupts. This supports the
  test-bench which may decide to deliver ACLINT interrupts by poking the MIP CSR, in which
  case deliver_interrupts should be set to false.
* adjust_time: value to artificially add to a time_compare register of the ACLINT whenever
  such register is written by a store instruction, this is used to reduce the frequency of
  timer interrupts and is relevant for booting a Linux image (Whisper uses the instruction
  count to fake a timer value and that is too fast for Linux which expect a much lower
  frequency for its timer). Default value is 10000.
* timecmp_reset: reset value of mtimecmp

###  simple_interrupt_generator
Address of a 32-byte memory-mapped device, register-compatible with the simple
interrupt generator of the RISC-V Sail model, that raises and lowers interrupts on
stores so that a test can request them. It has three 32-bit registers:
* offset 0, version: reads 0x00010001 (version 1.1); writes are ignored.
* offset 4, platform interrupts: reads 0. A write sets (bit 31 = 1) or clears (bit 31 = 0)
  the pending bits of MIP selected by bits 11 (MEIP), 9 (SEIP), 3 (MSIP) and 1 (SSIP).
  These bits are OR-ed into MIP as read, so a software write to MIP.SSIP or MIP.SEIP
  does not clear them. SEIP and SSIP are ignored when S is disabled.
* offset 8, guest external interrupts (only while H is enabled): reads 0. A write sets
  (bit 31 = 1) or clears (bit 31 = 0) the HGEIP bit whose number (1 to GEILEN) is in bits 5:0.

Any other scalar load or store to the region takes an access fault: a size other than 4 bytes, a
misaligned address (unless the hart raises address-misaligned first), another offset, a
store that sets a bit not listed above, or a guest number outside 1 to GEILEN.

###  enable_mtip
When set to false, disable delivery of the MTIP interrupts (bit 7 in MIP). Default is true.
This is useful to the test-bench which delivers such interrupts by poking MIP.MTIP.

###  enable_stip
When set to false, the stimecmp comparator (Sstc) no longer sets or clears the STIP
interrupt (bit 5 in MIP). Default is true. The stimecmp CSR remains implemented and
writable, and menvcfg.STCE still makes MIP.STIP read-only to software writes. This is
useful to the test-bench which delivers such interrupts by poking MIP.STIP.

###  map_illegal_privilege_to_lowest
WARL policy for unsupported privilege encodings written to `mstatus.MPP`,
`mnstatus.MNPP` and the mode `dcsr.PRV` and `dcsr.V` name together (Reserved, a
mode the hart does not implement, or V=1 with PRV=M). For `dcsr` the policy applies
to CSR writes and to pokes, and `dcsr.V` reads 0 without the H extension; CSR writes
reach PRV and V only where the configured `dcsr` write mask includes bits 1:0 and 5.

When false (default), keep the previous field value if that value is still a
supported mode. That matches RTL.

When true, map the write to the least-privileged implemented mode (User if U is
present, else Supervisor if S is present, else Machine). That is the conservative
behavior Whisper used for `mstatus.MPP` and `mnstatus.MNPP` before this option existed.

If the previous value is itself no longer legal (for example Supervisor after S
is disabled), both settings fall back to the least-privileged implemented mode.

###  reset_vec
Defines the program counter (PC) value after reset. The ELF file
entry point will supersede the reset_vec value unless --raw is
used. The value of the --startpc option will supersede both the
reset_vec and the ELF file entry point. In interactive mode, a reset
command will change the program counter to the value of reset_vec.


###  nmi_vec
Defines the address of the handler of non-maskable interrupts.

###  nmi_exception_vec
Defines the address of the handler of exceptions encountered while
handling non-maskable interrupts.

### indexed_nmi

When false, the PC after an NMI will be base value defined by nmi_vec.
When true, the PC will be the base plus 4 times the NMI cause. Default
value is false.

Similarly, when false, then after an exception while in the NMI interrupt
handler, the PC will be the base value defined by nmi_exception_vec.
When true, the PC will be the base plus 4 times the exception cause.


### auto_increment_timer

When false, Whisper will not increment the timer value after each executed
instruction. This is useful to the test-bench which may want to explicitly set the timer
values to control when a timer interrupt should be delivered. Default value is true.

### enable_triggers
Enable support for debug triggers when set to true. Deprecated: add "sdtrig" to the
"isa" tag instead.

### trigger_use_tcontrol
Selects how triggers with action 0 (breakpoint exception) are kept from firing in a trap
handler: one of the two reentrancy options of the debug spec. Triggers with other actions
are not affected. Default is true.

When set to true (option 2), such triggers neither match nor fire in machine mode while
the MTE field of the TCONTROL CSR is zero. Bit 3 (breakpoint) of MEDELEG is read-only
zero. The TCONTROL CSR must be implemented: without it, MTE is taken as zero and such
triggers never fire in machine mode.

When set to false (option 1), the MTE and MPTE fields of the TCONTROL CSR are not
implemented: they are read-only zero and are not updated by traps and mret. Such triggers
neither match nor fire:
* in machine mode while MSTATUS.MIE is zero;
* in supervisor mode while MSTATUS.SIE is zero, if bit 3 of MEDELEG is one;
* in virtual supervisor mode while VSSTATUS.SIE is zero, if bit 3 of both MEDELEG and
  HEDELEG is one.

### disabled_trigger_read_mask
Defines a mask to be used when the TDATA1 CSR is read by a CSR instruction and the type
field of TDATA1 is 15 (disabled). The mask is anded with the internal value of TDATA1 to
produce an effective read value. The default value of the mask (0xf800_0000 for rv32)
makes the most significant 5 bits of TDATA1 visible and clears the remaining bits.

### clear_tdata1_when_disabled
When set to true, clear the bits of TDATA1 CSR (except for TYPE and DMODE) whenever a CSR
instruction attempts to write it and the incoming type field is "disabled".

### address_triggers_report_ea
When set to true, report in xTVAL the effective address of the address range that
matched a trigger and caused an exception.  When set to false, report in xTVAL the
smallest address in the range that matched a trigger and caused an exception. Default
is false. Example, if a lw instruction has an effective data address a0, and its
address range matches a trigger at a0+2 causing an exception, then we will report
a0 in xTVAL if address_triggers_report_ea is set to true; otherwise, we will report
a0+2. For a CBO instruction, the address range is the whole cache block. To be spec
compliant, this parameter should be set to false.

### trigger registers

Each trigger register is associated with up to 4 components tdata1, tdata2, tdata3, and
tinfo. Here's an example of how to configure the reset values and masks of these
components in a system with 2 trigger registers (the mask and reset values are made up):

```
     "triggers" : [
         {
	    "reset"    : [0, 0, 0, "0x1008040"],
	    "mask"     : ["0xffffffff", "0xffffffff", "0xffffffff", 0],
	    "poke_mask": ["0xffffffff", "0xffffffff", "0xffffffff", 0]
         },
         {
	    "reset"    : [0, 0, 0, "0x1008040"],
	    "mask"     : ["0xffffffff", "0xffffffff", "0xffffffff", 0],
	    "poke_mask": ["0xffffffff", "0xffffffff", "0xffffffff", 0]
         }
     ],
```
The types a trigger supports are the bits set in the info field of its tinfo. A trigger
configured without tinfo (fewer than 4 components, or an info field of 0) supports only the
type of its tdata1 reset value.

### all_ld_st_addr_trigger

Value is true or false (default is true). Enable/disable matching on all possible
addresses in a load/store access [address, address+size-1].  If disabled, matching will be
done on the first address of a load/store access.

### all_inst_addr_trigger
Value is true or false (default is true). Enable/disable matching on all possible addresses
in an instruction fetch access [address, address+size-1]. If disabled, matching will be done
on the first address of an instruction.

### trigger_on_all_data_addr
Enable/disable matching on all possible addresses in a load/store access for a particular
match type.  Value is an array where each element is itself an array of 2 elements: the
first is an integer indicating the match type (see match field in MCONTROL6 in debug
spec), and the second is a Boolean indicating whether or not all-address-matching
is enabled.

### trigger_on_all_instr_addr
Similar to trigger_on_all_data_addr but for instruction addresses.

### trigger_supported_matches
The set of match values (match field of MCONTROL and MCONTROL6 in TDATA1) the triggers
support. A TDATA1 write whose match value is outside this set stores 0 (equal) in the match
field instead, as a write of a reserved value does. Since 0 is what every unsupported value
becomes, the set must contain 0: a configuration without it is an error. A negated value
(8, 9, 12 or 13) matches when the value it negates (0, 1, 4 or 5) does not, so the set must
also contain that value: a configuration with a negated value but not its base is an error.
A trigger whose match field holds a value outside the set anyway (from its reset value or a
poke) matches nothing, as one holding a reserved value. Value is an array of integers from
0-5, 8, 9, 12 and 13. Default is every value that is not reserved. Example, supporting only
the matches that are not negated (a write of 8, 9, 12 or 13 stores 0):
```
     "trigger_supported_matches" : [ 0, 1, 2, 3, 4, 5 ]
```

### trigger_unreadable_inst_size
Value is 2 or 4 (default is 4). The size, in bytes, an instruction address trigger takes
an instruction to have when its first halfword cannot be read before the fetch (it does
not translate, is not executable, or is outside memory). With all_inst_addr_trigger (or
trigger_on_all_instr_addr) enabled, the trigger compares that many addresses starting at
the pc. A first halfword that can be read gives the size, also when the second half of a
32-bit instruction cannot be read.

### trigger_types
Define the supported trigger types (type field in tdata1). Example:
```
     "trigger_types" : [ "none", "disabled", "mcontrol6" ]
```
The types "none" and "disabled" must not be excluded from "trigger_types". Possible values that
can be included with in "trigger_types" are:
```
   "none", "mcontrol", "icount", "itrigger", "etriger", "mcontrol6",
   "tmexttriger", and "disabled"
```
A CSR instruction that writes TDATA1 with a type the trigger does not support (missing from
"trigger_types", or not supported by the trigger: see "trigger registers") disables the
trigger: the type becomes 15 where the type field is writable, and the other writable bits
of TDATA1 except DMODE are cleared.

### trigger_actions
Define the supported trigger actions (action field in tdata1). Value is an array
of action names. Example:
```
  "trigger_actions" : [ "raisebreak", "icount", "mcontrol6" ]
```

The action "raisebreak" cannot be excluded. Possible values that can be included with in
"trigger_actions" are:
```
   "raisebreak", "enterdebug", "starttrace", "stoptrace", "emittrace", "external0",
   and "external1"
```

### trigger_actions_per_type

Define the supported trigger actions (action field in tdata1) for the given trigger
types. The value is an object mapping a trigger type (string) to an array of trigger
actions (strings). If bot trigger_actions and trigger_actions_per_type are present,
then trigger_actions is processed first and applies to all type. Example:
```
  "trigger_actions_per_type" : {
    "mcontrol6" : [ "raisebreak", "enterdebug", "starttrace", "stoptrace" ],
    "icount" : [ "raisebreak", "enterdebug" ]
  }
```

### trigger_napot_maskmax
Define the number of maximum bits that the NAPOT mask can support (maskmax): the
largest NAPOT range is 2^maskmax bytes. Legal values are 1 to 63 for RV64 (1 to 31
for RV32), and the default is the largest. It is the value of the maskmax field of
an mcontrol (type 2) trigger, and it decides how the tdata2 of an mcontrol6 NAPOT
trigger is legalized.

### trigger_clear_unsupported_action
Clear action field when written with reserved value. By default, prior value is
preserved.

### stee

The static trusted execution environment (STEE) configuration is an object with the
following fields:

* zero_mask: if bit i is set in the zero_mask value, then bit i must be zero in every
  load/store address; otherwise, the address will be invalid and will result in an
  access-fault exception.

* secure_mask: if bit i is set in the secure_mask value, then bit i must be one in a
  load/sore address in order for that address to be considered secure.

* secure_region: insecure writes to this region will be ignored, insecure reads will
  either trap or will produce zero depending on trap_insecure_load.

* trap_insecure_load: when set to true, an insecure read from a secure region will trap;
  when set to false (default), such a read will yield zero. This applies to reads
  resulting from data loads or from instruction fetches.


Example:
```
    "stee" : {
      "zero_mask" :     "0xff70000000000000",
      "secure_mask":    "0x0080000000000000",
      "secure_region": ["0x0001000000000000", "0x0002000000000000"]
    },

```

### APLIC

Place holder for APLIC configuration.

### IOMMU

Place holder for IOMMU configuration.

<a name="Consistency"/>

# Memory Consistency Checks

When run in server or interactive modes, Whisper will check the RISC-V
weak memory ordering rules also known as preserved program order (PPO)
rules. This feature is enabled by setting the
"enable_memory_consistency" to "true" in the configuration file or by
using "--mcm" on the command line. Detailed information about the PPO
rules can be found in chapter 17 of the the [RISC-V unprivileged specs.](https://github.com/riscv/riscv-isa-manual/releases/download/draft-20221206-b7080e0/riscv-spec.pdf)

By default, we check the ordering rules of the weak memory ordering
model (RVWMO). If the enable_tso configuration tag is set to true, we
check the re-ordering rules of the total-store-order memory model.

Whisper expects to be notified about read and write operations and it
expects such operations to be associated with time stamps. Each memory
instruction (load/store/amo) is associated with one or more memory
read/write operation. A memory operation may occur before/after the
corresponding instruction is retired. Memory operations from two
different instructions may occur in a global memory order that is
different than the program order of those instructions.

A read operation has an instruction tag, an address, a size, a data
value, and an indication of whether or not the data was forwarded from
inside the core (internal) or it came from the memory system
(external). The interactive command for a read operation has the form:
```
   time=<time-stamp> hart=<id>  mread <tag> <addr> <size> <data> <ie>
```
A merge buffer insert has an instruction tag, an address, a size, and
data value. The operation signifies a transfer of the data to the
store buffer. The interactive command for a merge buffer insert has
the form:
```
   time=<time-stamp> hart=<id> mbinsert <tag> <addr> <size> <data>
```
A merge buffer write implies the transfer of data from the merge
buffer to the external memory. This is when the write operations
accumulated in the merge buffer become visible to the global memory
system. The interactive command for a merge buffer write is:
```
   time=<time-stamp> hart=<id> mbwrite <addr> <data>
```
Similarly, we provide server mode commands that allows a client
(typically test bench code running in a Verilog simulator) to provide
whisper information about the time, hart-id, size, instruction tag and
data of read/write operations associated with load/store/amo
instructions. We use such information to check the preserved program
order (ppo) rules of RISC-V.

<a name="ArchTests"/>

# Running the RISC-V Architectural Tests

The RISC-V Architectural Certification Tests (ACT4, on the `act4` branch of
[riscv-arch-test](https://github.com/riscv/riscv-arch-test/tree/act4)) include
Whisper configurations in `config/whisper/`: `whisper-rv32-m`, `whisper-rv32-mu`,
`whisper-rv32-max` and their RV64 counterparts. Each one holds a Whisper JSON
configuration file and a `run_cmd.txt` with the Whisper command used to run the tests.
RISCOF is no longer used to run the architectural tests.

Install the prerequisites listed in the riscv-arch-test README (mise, a RISC-V
compiler, and the Sail reference model). Put the `whisper` executable on your `PATH`:
either add the build directory (`build-Linux` after `make`) or run
`make install INSTALL_DIR=<dir>` and add `<dir>`. Then run:

```
git clone -b act4 https://github.com/riscv/riscv-arch-test.git
cd riscv-arch-test
make whisper              # all Whisper configurations
make whisper-rv64-max     # a single configuration
```

Each target generates the tests, compiles self-checking ELFs into
`work/<config>/elfs`, runs every ELF on Whisper, and reports each test as passed or
failed. Set `EXTENSIONS` (e.g. `EXTENSIONS=I,M`) to build and run a subset of the
tests, and `DEBUG=True` to also write a Whisper log for each test (this makes ELF
generation much slower). riscv-arch-test's own CI builds Whisper at the commit pinned in
`.github/scripts/install-whisper.sh`.

A few test suites are expected to fail on Whisper because the Sail reference model
cannot match Whisper's configuration. riscv-arch-test's CI skips them; they are listed,
with the reason for each, under `exclude_extensions` in `config/whisper/ci.yaml`. To
skip them locally, pass the same names, e.g.
`make whisper EXCLUDE_EXTENSIONS=H_vucsr,Ssstrict_Sm_CSR,...`.

The expected results compiled into the ELFs come from running Sail with each
configuration's `sail.json` and UDB configuration file (`whisper-*.yaml`), so a test
configuration is the whole directory, not just `whisper.json`. To test a different
Whisper build, change the command in `run_cmd.txt` or run the ELFs directly with
`./run_tests.py "<whisper command>" work/<config>/elfs`. To test a different hart
configuration, copy one of the `config/whisper/` directories and change
`whisper.json`, `sail.json` and the UDB file together.

<a name="Coverage" />

# Enabling Code Coverage

C++ code coverage for Whisper can be configured and collected on Linux with minimal effort using [gcov](https://gcc.gnu.org/onlinedocs/gcc/Gcov-Intro.html) and [lcov](https://github.com/linux-test-project/lcov).

To enable and collect C++ code coverage:

1. Pass the `--coverage` flag to the compiler and linker.  Note: coverage should be
enabled with optimization disabled to get the most accurate line information.

    - When compiling using the Makefile, invoke `make` with `OFLAGS="-g -O0 --coverage"`.
      If done successfully, a .gcno file should exist in the build folder beside the .d
      and .o file for each source file included in the build.

    - When compile using bazel, invoke `bazel build` with `--compilation_mode dbg
      --collect_code_coverage --instrumentation_filter=rvcore,whisper`.  If done
      successfully, a .gcno file should exist in the bazel-bin/_objs folder (or sub-folder
      for the target) beside the .d and .o file for each source file included in the
      build.

2. Run a test or set of tests that invokes the whisper executable created in step 1.
Coverage information will be aggregated across invocations into a .gcda file for each
source file in the build.  These .gcda files should be created beside the .gcno file but
may be put in a different place depending on the working directory.  Running tests from
the repository root should prevent this issue, but some test flows (e.g. the
[architectural tests](#ArchTests)) run Whisper from their own working directory.  The
output directory of these .gcda files can be controlled using the `GCOV_PREFIX` and
`GCOV_PREFIX_STRIP` environment variables, so set these values if necessary so that the
.gcda file is created next to the .gcno file (for example, a local bazel build likely
requires `GCOV_PREFIX=[Whisper repo root absolute path]` and `GCOV_PREFIX_STRIP=3`).
For the architectural tests, the variables can be set at the start of the command in
`run_cmd.txt`.

3. Use `lcov` to aggregate the coverage information from the .gcda files into a single
coverage report.  Invoke `lcov` with `--output-file [report name; for example,
_coverage_report.dat] --directory [path to directory containing .gcno and .gcda files]
--base-directory [Whisper repo root absolute path] --capture --no-external`.  If done
correctly, a file with the name passed to `lcov` in the `--output-file` parameter will be
created and should not be empty.

4. (optional) Generate an html report using `genhtml`.  `genhtml` should be invoked using
`-o [collateral output directory] [coverage report file from step 3]`.  The index.html
page in the output directory can then be opened using a web browser.

Note that for any test defined using bazel and run with `bazel test`, steps 2 and 3 will be handled automatically by bazel, and the final coverage report should exist inside bazel-out/_coverage.

<a name="Python" />

# Python Support

There is basic support for python bindings with [pybind11](https://pybind11.readthedocs.io/en/stable/) and its corresponding [Bazel support](https://github.com/pybind/pybind11_bazel). The shared library can be built with `make all`.

Example:
```
    import whisper

    s = whisper.system.System64("config.json")
    h = s.harts()[0]
    h.step()
    print(h.x1)
```

The hart registers are exposed as class attributes and implement step/run functionality.

<a name="Limitations"/>

# Limitations

Changing XLEN at run time by writing to the MISA register is not supported. Having SXLEN
different from XLEN is not supported. Same for UXLEN.

The "round to nearest break tie to max magnitude" rounding mode is not
supported if Whisper is compiled withou the softfloat library:
```
   make SOFT_FLOAT=0
```

<a name="Supported" />

# Supported Extensions

A, B, C, D, E, F, H, I, M, N, S, U, V, Zba, Zbb, Zbc, Zbs, Zfh, Zfhmin, Zlsseg, Zknd,
Zkne, Zknh, Zbkb, Zbkc, Zbkx, Zksed, Zksh, Zkr, Svinval, Svnapot, Zicbom, Zicboz, Zicbop,
Zawrs, Zmmul, Zvfh, Zvfhmin, Zvbb, Zvbc, Zvkg, Zvkned, Zvknha, Zvknhb, Zvksed, Zvksh,
Zvkb, Zicond, Zca, Zcb, Zcf, Zcd, Zfa, Zfbfmin, Zvfbfmin, Zvfbfwma, Zvqdotq, Sstc, Svpbmt,
Svadu, Svade, Smaia, Ssaia, Zacas, Zimop, Zcmop, Smrnmi, Zicsr, Zicntr, Zihpm, Zifencei,
Zihintpause, Smmpm, Ssnpm, Smnpm, Sscofpmf, Smstateen, Ssqosid, Sdtrig, Zicfilp, Zicfiss,
Zic64b, Ziccamoa, Ziccif, Zicclsm, Ziccrse, Za64rs, Zaamo, Zalrsc, Zihintntl, Zvzip,
Zvabd, Smdbltrp, Ssdbltrp, Zibi, Zabha, Zalasr, Zilx, Svvptc, Zilsd, Zclsd, Zvfbfa, Zvfofp8min,
Smcsps, Sscsps, Smip, Ssip, Smijt, Ssijt, Smehv, Ssehv, Smnip, Ssnip,
Smidctrl, Ssidctrl, Smcdeleg, Smcsrind, Sscsrind, Smcntrpmf, Smepmp, Zvqwdota8i,
Zvqwbdota8i, Zvqwdota16i, Zvqwbdota16i, Zvfbdota32f, Zvfwdota16bf, Zvfqwdota8f,
Zvfqwbdota8f, Zvfwbdota16bf, Svrsw60t59b, Zvtbase, Zvt8e, Zvt16e, Zvt64e, Zvti8i32mm,
Zvtofp8fmm, Zvtfp16fmm, Zvtbf16fmm, Zvtfmm, Zvtdmm

The Zvt (matrix multiply) extensions follow version 0.5 of the Zvt specification. Zvt8e,
Zvt16e, and Zvt64e (TEW=8, 16, and 64 tile moves, loads, and stores) require Zvtbase. Each
computational extension requires Zvtbase and the tile moves/loads/stores of its
multiplicand width: Zvti8i32mm and Zvtofp8fmm require Zvt8e, Zvtfp16fmm and Zvtbf16fmm
require Zvt16e, Zvtdmm requires Zvt64e. A SEW/TWIDEN combination that is not supported by
any enabled Zvt extension sets vtype.vill when configured with msetmtype[i].

To add a test, create a subdirectory with a Makefile providing `check` and
`clean` targets.

| Test | Checks |
|------|--------|
| `aia-vs-no-imsic` | That VS-mode and VU-mode accesses to `sireg*`, `stopei`, `vsireg` and `vstopei` raise the virtual-instruction exception the AIA specification gives, and HS-mode accesses to `vsireg*` and `vstopei` the illegal-instruction exception, with and without an IMSIC and Smstateen, in RV64 and RV32; and that HS-mode `sireg` reaches the supervisor-level `iprio` array. |
| `amo-misal-priority` | That a misaligned AMO within a misaligned atomicity granule completes, and that a misaligned AMO or SC to an unmapped page takes the page fault and not an access fault, with the default `misaligned_has_priority`. |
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
| `zve32x-sew` | That with Zve32x or Zve32f in the ISA string a vsetvli with SEW=64 sets vill, and that it does not when Zve64x, Zve64f or Zve64d is also present. |
