function joint_angles = compute_aik(ee_pose)
    % Input is the end-effector_pose which is 4 x 4 Transformation matrix.
    % Output of this function should be joint angles [theta1; theta2; theta3 ; theta4] corresponding to the given end-effector_pose.
    % Use the schematic diagram provided in the project description to solve the inverse kinematics using analytical approach.

    % Link lengths
    d1 = 0.0931; % distance from link 2 to base
    L2 = 0.1059; % length of link from joint 2 to joint 3
    L3 = 0.1; % length of link from joint 3 to joint 4
    
    % Step 1: Transform from frame 4 to end-effector
    T4_to_ee = [1 0 0 0.1136;
                0 0 -1 0;
                0 1 0 0;
                0 0 0 1];
    
    % Compute transform of frame 4 wrt base:
    T_base_4 = ee_pose / T4_to_ee;
    
    % Extract position and rotation
    p4 = T_base_4(1:3,4);
    R = T_base_4(1:3,1:3);
    x4 = p4(1);
    y4 = p4(2);
    z4 = p4(3);
    
    % Step 2: Find theta1
    r13 = R(1, 3);
    r23 = R(2, 3);
    theta1 = atan2(-r13, r23);
    
    % Step 3: Find theta2 + theta3 + theta4
    r31 = R(3, 1);
    r32 = R(3, 2);
    theta234 = atan2(-r31, -r32);

    % Step 4: Find theta3
    r_prime = hypot(x4, y4); % sqrt(x4^2 + y4^2)
    z_prime = z4 - d1;
    d = hypot(r_prime, z_prime);
    cos_theta3 = (d^2 - L2^2 - L3^2) / (2 * L2 * L3);
    theta3_up = atan2(sqrt(1 - cos_theta3^2), cos_theta3);
    theta3_down = atan2(-sqrt(1 - cos_theta3^2), cos_theta3);
    
    % Step 5: Find theta2
    beta = atan2(z_prime, r_prime);
    psi = atan2(L3 * sin(theta3_up), L2 + L3 * cos(theta3_up));
    theta2_up = -beta - psi;
    theta2_down = psi - beta;
  
    % Step 6: Find theta4
    theta4_up = theta234 - theta2_up - theta3_up;
    theta4_down = theta234 - theta2_down - theta3_down;
    
    % Step 7: Choose elbow up configuration
    theta2 = theta2_up;
    theta3 = theta3_up;
    theta4 = theta4_up;
    
    % Step 8: Apply offsets
    % Note: The URDF files and the interface of PincherX-100 have been developed with a constant offset added to the joint angles. 
    % After solving the inverse kinematics of this robot to obtain the joint angles implied by the DH frames,
    % you should add 1.2341 radians to theta2 and subtract 1.2341 from theta3 before using these angles in the provided simulation code or on the actual robot.
    % Refer to the project document for better understanding.
    OFFSET = 1.2341;
    theta2 = theta2 + OFFSET;
    theta3 = theta3 - OFFSET;
    
    % Return joint angles
    joint_angles = [theta1; theta2; theta3; theta4];
end
