// All lengths are metres, masses kg, forces N. No animation drives body poses.
export const MODEL_ID = 'homunculus-07-recovery-arena1';
export const joints = [];
function hinge(name, axis, range, kp=65) {
  joints.push({name,kp});
  return `<joint name="${name}" axis="${axis}" range="${range}"/>`;
}
function arm(side) {
  const s = side==='L'?1:-1;
  return `<body name="${side}upperarm" pos="0 ${s*.23} .22">
    ${hinge(side+'shoulder_pitch','0 1 0','-120 120',35)}
    ${hinge(side+'shoulder_roll','1 0 0','-95 95',35)}
    ${hinge(side+'shoulder_yaw','0 0 1','-90 90',25)}
    <geom type="capsule" fromto="0 0 0 0 ${s*.06} -.28" size=".048" mass="1.4"/>
    <body name="${side}forearm" pos="0 ${s*.06} -.28">
      ${hinge(side+'elbow','0 1 0','-135 5',28)}
      <geom type="capsule" fromto="0 0 0 0 0 -.25" size=".038" mass=".9"/>
      <body name="${side}palm" pos="0 0 -.27">
        ${hinge(side+'wrist','0 1 0','-65 65',12)}
        <geom name="${side}palm_geom" type="box" size=".047 .045 .06" mass=".25" rgba=".9 .68 .42 1"/>
        <body name="${side}finger" pos=".043 0 -.055">
          ${hinge(side+'finger','0 1 0','-70 5',3)}
          <geom type="capsule" fromto="0 0 0 0 0 -.095" size=".015" mass=".07" rgba=".9 .68 .42 1"/>
        </body>
        <body name="${side}thumb" pos="-.043 0 -.035">
          ${hinge(side+'thumb','0 1 0','-5 70',3)}
          <geom type="capsule" fromto="0 0 0 0 0 -.085" size=".018" mass=".06" rgba=".9 .68 .42 1"/>
        </body>
      </body>
    </body>
  </body>`;
}
function leg(side) {
  const s=side==='L'?1:-1;
  return `<body name="${side}thigh" pos="0 ${s*.105} -.06">
    ${hinge(side+'hip_pitch','0 1 0','-105 65',110)}
    ${hinge(side+'hip_roll','1 0 0','-40 40',90)}
    <geom type="capsule" fromto="0 0 0 0 0 -.4" size=".068" mass="4"/>
    <body name="${side}shin" pos="0 0 -.4">
      ${hinge(side+'knee','0 1 0','0 135',110)}
      <geom type="capsule" fromto="0 0 0 0 0 -.39" size=".049" mass="2.5"/>
      <body name="${side}foot" pos="0 0 -.39">
        ${hinge(side+'ankle_pitch','0 1 0','-55 45',65)}
        ${hinge(side+'ankle_roll','1 0 0','-30 30',55)}
        <geom name="${side}foot_geom" type="box" pos=".065 0 -.045" size=".14 .065 .045" mass=".8" rgba=".33 .64 .62 1"/>
      </body>
    </body>
  </body>`;
}
export const XML = `<mujoco model="HOMUNCULUS 07">
  <compiler angle="degree"/>
  <option timestep=".005" integrator="implicitfast" gravity="0 0 -9.81" iterations="40"/>
  <default>
    <joint type="hinge" limited="true" damping="2" armature=".025"/>
    <geom friction=".9 .01 .001" condim="4" rgba=".6 .77 .77 1" solref=".015 1"/>
    <position ctrllimited="true" forcelimited="true"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="6 6 .1" rgba=".12 .18 .22 1"/>
    <geom name="wall_xp" type="box" pos="2.6 0 1.5" size=".12 2.72 1.5" rgba=".3 .55 .6 .13"/>
    <geom name="wall_xn" type="box" pos="-2.6 0 1.5" size=".12 2.72 1.5" rgba=".3 .55 .6 .13"/>
    <geom name="wall_yp" type="box" pos="0 2.6 1.5" size="2.6 .12 1.5" rgba=".3 .55 .6 .13"/>
    <geom name="wall_yn" type="box" pos="0 -2.6 1.5" size="2.6 .12 1.5" rgba=".3 .55 .6 .13"/>
    <geom name="ceiling" type="box" pos="0 0 3.12" size="2.72 2.72 .12" rgba=".3 .55 .6 .025"/>
    <body name="pelvis" pos="0 0 1.02"><freejoint name="root"/>
      <geom type="box" size=".105 .15 .085" mass="5"/>
      <body name="torso" pos="0 0 .1">
        ${hinge('waist_pitch','0 1 0','-45 45',100)}
        ${hinge('waist_roll','1 0 0','-35 35',90)}
        <geom type="capsule" fromto="0 0 0 0 0 .28" size=".13" mass="8"/>
        <body name="head" pos="0 0 .47">
          ${hinge('neck','0 1 0','-40 40',15)}
          <geom type="sphere" size=".105" mass="2.5" rgba=".9 .79 .61 1"/>
          <geom type="sphere" pos=".095 .04 .025" size=".018" mass=".001" contype="0" conaffinity="0" rgba=".1 .2 .24 1"/>
          <geom type="sphere" pos=".095 -.04 .025" size=".018" mass=".001" contype="0" conaffinity="0" rgba=".1 .2 .24 1"/>
        </body>
        ${arm('L')}${arm('R')}
      </body>
      ${leg('L')}${leg('R')}
    </body>
    <body name="ball" pos=".53 .23 .12"><joint name="ball_free" type="free" damping=".06"/><geom name="ball_geom" type="sphere" size=".09" mass=".25" rgba=".93 .55 .3 1"/></body>
    <body name="block" pos=".55 -.24 .11"><joint name="block_free" type="free" damping=".06"/><geom name="block_geom" type="box" size=".075 .075 .075" mass=".3" rgba=".61 .56 .87 1"/></body>
    <body name="small_block" pos=".22 .38 .08"><joint name="small_free" type="free" damping=".02"/><geom name="small_geom" type="box" size=".035 .035 .035" mass=".06" rgba=".87 .74 .36 1"/></body>
  </worldbody>
  <actuator>${joints.map(j=>`<position name="motor_${j.name}" joint="${j.name}" kp="${j.kp}" ctrlrange="-2.5 2.5" forcerange="-${j.kp} ${j.kp}"/>`).join('')}</actuator>
</mujoco>`;
