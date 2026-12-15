# The sw (tag 9) is split at the memory type boundary 0x80004040. Its cacheable half is
# inserted and drained (mbwrite of the line 0x80004040) while its non-cacheable half (line
# 0x80004000) is still in flight. The sw stays undrained, but none of its undrained bytes
# are in the line of the cbo.flush (tag 11), so there is no PPO rule 1 failure.
hart=0 time=10 step 8 1
hart=0 time=100 mbinsert 9 0x80004040 2 0x0
hart=0 time=110 mbwrite 0x80004040 0x00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000
hart=0 time=120 step 1 9
hart=0 time=130 step 1 10
hart=0 time=140 mbbypass 11 0x80004040 0 0x0 0 0 1
hart=0 time=141 step 1 11
hart=0 time=150 mbbypass 9 0x8000403e 2 0x7ff 0 0 0
hart=0 time=200 step 1 12
# The vse8.v (tag 13) has four byte elements at 0x8000407e..0x80004081. Elements 0 and 1
# are inserted for the line 0x80004040 and stay in flight. Elements 2 and 3 are inserted
# for the line 0x80004080 and drained by an mbwrite. The store stays undrained, but none of
# its undrained bytes are in the line of the cbo.flush (tag 15): no PPO rule 1 failure.
hart=0 time=210 mbinsert 13 0x8000407e 1 0x7 0 0
hart=0 time=211 mbinsert 13 0x8000407f 1 0x7 1 0
hart=0 time=212 mbinsert 13 0x80004080 1 0x7 2 0
hart=0 time=213 mbinsert 13 0x80004081 1 0x7 3 0
hart=0 time=250 mbwrite 0x80004080 0x00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000707
hart=0 time=300 step 1 13
hart=0 time=301 step 1 14
hart=0 time=400 mbbypass 15 0x80004080 0 0x0 0 0 1
hart=0 time=401 step 1 15
quit
