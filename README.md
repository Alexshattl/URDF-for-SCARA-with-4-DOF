Next, we proceed with the following commands. First, we import the URDF model. The data format must be set to row. 

%% 1. Import the model from the URDF file 

robot = importrobot('scara_4dof.urdf'); 

robot.DataFormat = 'row'; 

We display the detailed structure and parameters of the complex objects in the Command Window. 

showdetails(robot);   % Check link names and joint limits 

Next, we apply inverse kinematics to the robot. 

%% 2. Inverse Kinematics Solver 

ik = inverseKinematics('RigidBodyTree', robot); 

We define the rotational degrees of freedom (roll, pitch, and yaw) and the Cartesian axes (X, Y, and Z). 

% Weights [Roll Pitch Yaw X Y Z] 

% 4-DOF SCARA: controls only Yaw and XYZ position 

weights = [0 0 1 1 1 1]; 

We retrieve the initial robot configuration. 

initialConfig = homeConfiguration(robot); 

The desired Cartesian position is defined by the X, Y, and Z coordinates, with a yaw angle of 45°. 

%% 3. Desired Pose 

desiredPosition = [0.40, 0.15, 0.22];   % X, Y, Z [m] desiredYaw = deg2rad(45); 

We convert a set of Euler angles into a 4×4 homogeneous transformation matrix representing a pure rotation in 3D space. 

desiredOrientation = eul2tform([desiredYaw, 0, 0], 'ZYX'); 

We convert a 3D translation vector into a 4×4 homogeneous transformation matrix. 

targetPose = trvec2tform(desiredPosition) * desiredOrientation; 

We solve the inverse kinematics problem. 

%% 4. Solve Inverse Kinematics 

[solutionConfig, info] = ik('end_effector', targetPose, weights, initialConfig); 

We verify the result by checking the solver status, pose error, and number of iterations. If the pose error exceeds 10⁻³, the target point may be outside the robot's workspace. 

%% 5. Verify the Result 

fprintf('Solver status: %s\n', info.Status); 

fprintf('Pose error: %.2e\n', info.PoseErrorNorm); 

fprintf('Iterations: %d\n', info.Iterations); 

if info.PoseErrorNorm > 1e-3 

warning('The solution did not converge: the target point may be outside the workspace.'); 

end 

disp('Solution [q1(rad), q2(rad), d3(m), q4(rad)]:'); disp(solutionConfig); 

fprintf('q1 = %.2f°, q2 = %.2f°, d3 = %.3f m, q4 = %.2f°\n', ... rad2deg(solutionConfig(1)), rad2deg(solutionConfig(2)), ... solutionConfig(3), rad2deg(solutionConfig(4))); 

We check the position and yaw angle achieved by the robot using the transformation matrix for the calculated robot configuration. 

%% 6. Verify Using Forward Kinematics 

T = getTransform(robot, solutionConfig, 'end_effector'); 

fprintf('Achieved position: [%.3f %.3f %.3f]\n', T(1:3,4)); 

fprintf('Achieved yaw: %.2f°\n', rad2deg(tform2eul(T, 'ZYX'))); 

Finally, we visualize the robot configuration. 

%% 7. Visualization 

figure; 

show(robot, solutionConfig); 

hold on; 

plot3(desiredPosition(1), desiredPosition(2), desiredPosition(3), ... 

'r*', 'MarkerSize', 12); 

title('SCARA - IK Solution'); 

# ### Command Window Output 

# >> Exercise1 

Robot: (4 bodies) 

Idx            Body Name     Joint Name     Joint Type            Parent Name(Idx)   Children Name(s) ---            ---------     ----------     ----------            ----------------   ---------------- 

1               link_1        joint_1       revolute                base_link(0)   link_2(2) 2               link_2        joint_2       revolute                   link_1(1)   vertical_link(3) 3        vertical_link        joint_3      prismatic                   link_2(2)   end_effector(4) 4         end_effector        joint_4       revolute            vertical_link(3) 

Solver status: success 

Pose error: 9.69e-09 

Iterations: 23 

Solution [q1(rad), q2(rad), d3(m), q4(rad)]: 

-0.2519    1.3694   -0.0800   -0.3322 

q1 = -14.43°, q2 = 78.46°, d3 = -0.080 m, q4 = -19.03° 

Achieved position: [0.400 0.150 0.220] 

Achieved yaw: 45.00° 

# ### Results and Discussion 

As a result, we obtain the following data: 

- The 4-DOF mechanism has been successfully solved. 

- The pose error is practically zero (9.69 × 10⁻⁹). 

- The solver required 23 iterations to find the solution. 

- The resulting joint configuration is: 

q_1=-0.2519 rad q_2=78.46 circ d_3=-0.08\ m q_4=-19.03 circ 

The position obtained through forward kinematics is: 

[ [X,Y,Z]=[0.40,\ 0.15,\ 0.22]m ] 

The robot is not redundant for the specified task, since the four degrees of freedom are used to control the three Cartesian position coordinates and the yaw orientation. 

### Cartesian Position Variation with Respect to the Joint Variables 

The variation of the Cartesian coordinates of the end effector as a function of the joint variables is given by: 

X=L_1\cos(q_1)+L_2\cos(q_1+q_2) 

Y=L_1\sin(q_1)+L_2\sin(q_1+q_2) 

Z=Z_0-d_3 

The partial derivative of X with respect to q₁ is: 

\frac{\partial X}{\partial q_1} = -L_1\sin(q_1)-L_2\sin(q_1+q_2) 

The partial derivative of X with respect to q₂ is: \frac{\partial X}{\partial q_2} = -L_2\sin(q_1+q_2) 

The partial derivative of Y with respect to q₁ is: \frac{\partial Y}{\partial q_1} = L_1\cos(q_1)+L_2\cos(q_1+q_2) 

The partial derivative of Y with respect to q₂ is: \frac{\partial Y}{\partial q_2} =L_2\cos(q_1+q_2) 

### Jacobian Matrix 

The Jacobian matrix of the mechanism is defined as: 

J(q)=\frac{\partial X}{\partial q} 

\[ J(q)= \begin{bmatrix} \frac{\partial X}{\partial q_1}& \frac{\partial X}{\partial q_2}\\ \frac{\partial Y}{\partial q_1}& \frac{\partial Y}{\partial q_2} \end{bmatrix} \] 

Substituting the partial derivatives, we obtain: 

\[ 

J(q)= 

\begin{bmatrix} -L_1\sin(q_1)-L_2\sin(q_1+q_2)& -L_2\sin(q_1+q_2)\\ L_1\cos(q_1)+L_2\cos(q_1+q_2)& L_2\cos(q_1+q_2) \end{bmatrix} \] ### Jacobian Determinant 

The determinant of the Jacobian matrix is: 

\[ \det(J(q))=L_1L_2\sin(q_2) \] 

This expression is used to identify the singular configurations of the SCARA mechanism. Singularities occur when: 

\[ \sin(q_2)=0 \] 

or equivalently: 

\[ 

q_2=k\pi,\quad k\in\mathbb{Z} \] 

At these configurations, the two revolute links are aligned, and the mechanism loses the ability to generate motion in certain Cartesian directions. 
