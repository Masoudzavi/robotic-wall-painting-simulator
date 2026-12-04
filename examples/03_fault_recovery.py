"""Lesson 4: a software event-log recovery exercise, not safety-rated control."""
from wall_painting.task import simulate_task

for recover in (False, True):
    result = simulate_task(fault_at_waypoint=48, recover=recover)
    m = result.metrics()
    print("\nrecover:", recover)
    print("state:", m['status'])
    print("completed:", m['waypoints_completed'], "/", m['waypoints_total'])
    print("duplicate logical commits:", m['duplicate_waypoints'])
    print("virtual elapsed [s] (not wall clock):", m['virtual_elapsed_s'])
print("NOTE: no hardware, sensors, timing benchmarks, or physical safety validation.")
