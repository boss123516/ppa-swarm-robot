# swarm_robot scenario

This scenario executes an identical Behavior Tree for a 4x4 grid cube relay task.

## BT structure

```xml
<Sequence>
  <ContributionCheck/>
  <FindContributableCube/>
  <SafetyCheck/>
  <Reach zone="{cube_current_zone}"/>
  <Pick cube="{target_cube}"/>
  <Reach zone="{closer_zone}"/>
  <Place zone="{closer_zone}"/>
</Sequence>