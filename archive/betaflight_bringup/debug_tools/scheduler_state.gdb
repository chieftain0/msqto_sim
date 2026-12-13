set pagination off
echo \n=== SAMPLE ===\n
echo gyroEnabled:\n
p *(unsigned char*)&'gyroEnabled.lto_priv.0'
echo desiredPeriodCycles:\n
p *(int*)&'desiredPeriodCycles.lto_priv.0'
echo lastTargetCycles:\n
p *(unsigned*)&'lastTargetCycles.lto_priv.0'
echo schedLoopStartCycles:\n
p *(int*)&schedLoopStartCycles
echo taskGuardCycles:\n
p *(int*)&taskGuardCycles
echo simRate:\n
p *(double*)&'simRate.lto_priv.0'
echo start_time sec nsec:\n
p ((long*)&'start_time.lto_priv.0')[0]
p ((long*)&'start_time.lto_priv.0')[1]
echo clock statics last.0 out.1 last.2 out.3:\n
p *(unsigned long*)&'last.0.lto_priv.0'
p *(unsigned long*)&'out.1.lto_priv.0'
p *(unsigned long*)&'last.2.lto_priv.0'
p *(unsigned long*)&'out.3.lto_priv.0'
echo micros now:\n
p ((unsigned(*)(void))micros)()
echo millis now:\n
p ((unsigned(*)(void))millis)()
echo rxState:\n
p *(int*)&'rxState.lto_priv.0'
thread apply all bt 8
