# The SC is performed (bypass) before the write of the other hart: the write is ordered
# after the SC and must not cancel the reservation, so Whisper must let the SC succeed.
hart=0 time=10 step 5 1
hart=0 time=100 mread 6 0x80004000 4 0x11
hart=0 time=101 step 1 6
hart=1 time=200 mbinsert 100 0x80004000 1 0x34 0 1
hart=0 time=300 mbbypass 7 0x80004000 4 0x55
hart=1 time=334 mbwrite 0x80004000 0x00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000034
hart=0 time=335 step 1 7
quit
