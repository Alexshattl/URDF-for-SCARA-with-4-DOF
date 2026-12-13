# URDF-for-SCARA-with-4-DOF
<robot name="scara_4dof">
  <!-- MATERIALES -->
  <material name="blue">
    <color rgba="0.1 0.3 0.8 1"/>
  </material>
  <!-- BASE -->
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.15"/>
      <geometry>
        <cylinder radius="0.12" length="0.30"/>
      </geometry>
      <material name="blue"/>
    </visual>
    <collision>
      <origin xyz="0 0 0.15"/>
      <geometry>
        <cylinder radius="0.12" length="0.30"/>
      </geometry>
    </collision>
  </link>

  <!-- JOINT 1: ROTACION -->
  <link name="link_1">
    <visual>
      <origin xyz="0.15 0 0"/>
      <geometry>
        <box size="0.30 0.06 0.06"/>
      </geometry>
      <material name="blue"/>
    </visual>
  </link>
  <joint name="joint_1" type="revolute">
    <parent link="base_link"/>
    <child link="link_1"/>
    <origin xyz="0 0 0.30"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1416" upper="3.1416" effort="20" velocity="2.0"/>
  </joint>

  <!-- JOINT 2: ROTACION -->
  <link name="link_2">
    <visual>
      <origin xyz="0.125 0 0"/>
      <geometry>
        <box size="0.25 0.05 0.05"/>
      </geometry>
      <material name="blue"/>
    </visual>
  </link>
  <joint name="joint_2" type="revolute">
    <parent link="link_1"/>
    <child link="link_2"/>
    <origin xyz="0.30 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.3562" upper="2.3562" effort="15" velocity="2.0"/>
  </joint>
  <!-- JOINT 3: MOVIMIENTO VERTICAL -->
  <link name="vertical_link">
    <visual>
      <origin xyz="0 0 0"/>
      <geometry>
        <cylinder radius="0.035" length="0.15"/>
      </geometry>
      <material name="blue"/>
    </visual>
  </link>
  <joint name="joint_3" type="prismatic">
    <parent link="link_2"/>
    <child link="vertical_link"/>
    <origin xyz="0.25 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.15"
           upper="0"
           effort="100"
           velocity="0.2"/>
  </joint>

  <!-- JOINT 4: ROTACION DE HERRAMIENTA -->
  <link name="end_effector">
    <visual>
      <origin xyz="0 0 -0.05"/>
      <geometry>
        <cylinder radius="0.04" length="0.10"/>
      </geometry>
      <material name="blue"/>
    </visual>
  </link>

  <joint name="joint_4" type="revolute">
    <parent link="vertical_link"/>
    <child link="end_effector"/>
    <origin xyz="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1416"
           upper="3.1416"
           effort="5"
           velocity="3.0"/>
  </joint>
</robot>
