# The cbo.flush (tag 4) is a size-0 cacheable bypass: it carries no data and must not
# allocate the line in the model, which the RTL does not hold. The NC store (tag 5) then
# goes to memory only. A later mdfetch/mdwriteback/mdevict of the line must not overwrite
# it with a stale copy, so the NC load (tag 6) must read the stored value.
hart=0 time=10 step 3 1
hart=0 time=100 mbbypass 4 0x80004000 0 0x0 0 0 1
hart=0 time=101 step 1 4
hart=0 time=200 mbbypass 5 0x80004000 8 0x55 0 0 0
hart=0 time=201 step 1 5
hart=0 time=300 mdfetch 0x80004000
hart=0 time=400 mdwriteback 0x80004000
hart=0 time=401 mdevict 0x80004000
hart=0 time=500 mread 6 0x80004000 8 0x55 0 0 0
hart=0 time=501 step 1 6
quit
