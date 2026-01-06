%% Global Robot Structure
global Px100;
global joint_positions pick_trvec drop_trvec approaching_pick_trvec approaching_drop_trvec obstacle_trvec USE_OBSTACLE;

% Define pick, drop and obstacle poses (You change it accordingly)
% For Obstacle case you can set USE_OBSTACLE to true.
pick_trvec = [0.15, 0.10, 0.08];  % Desired pick position
drop_trvec = [0.15, -0.10, 0.08];  % Desired drop position
USE_OBSTACLE = true;  % Set to false to disable obstacle
obstacle_trvec = [0.15, 0.0, 0.0]; % Obstacle position

% Defining lifting and approaching poses by adding vertical offset to the pick and drop poses
approaching_pick_trvec = pick_trvec+[0,0,0.06]; % Defining a waypoint above the pick pose to avoid hitting the payload
approaching_drop_trvec = drop_trvec+[0,0,0.06]; % Defining a waypoint above the drop pose to avoid hitting the payload

% Initialize simulation environment
init_robot_sim(pick_trvec, drop_trvec,obstacle_trvec);

% Main Loop
try
    % Call main task
    main_task();
catch ME
    disp('Error encountered:');
    disp(ME.message);
end

%% Main task for entire robot operation
function main_task()
    global Px100 pick_trvec drop_trvec approaching_pick_trvec approaching_drop_trvec obstacle_trvec;
    %% Reaching the Payload
    disp('Reaching the payload...');
    while true
        % Get the current joint positions
        current_joint_positions = get_current_joint_positions();
        current_pose = getTransform(Px100.robot_model, [current_joint_positions, Px100.currentConfig(5:end)], 'px100/ee_gripper_link');
        current_trvec = tform2trvec(current_pose);
        
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from current_trvec[x,y,z] to the approaching_pick_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the current_trvec[x,y,z] and the approaching_pick_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        
        MOVEMENT_THRESH = 0.02; % max movement threshold between waypoints
        % See function below main for the calculate_trajectory function I created
        joint_space_waypoints = calculate_trajectory_with_avoidance(current_trvec, approaching_pick_trvec, MOVEMENT_THRESH);
        
        % Execute the trajectory from current_trvec[x,y,z] to the approaching_pick_trvec[x,y,z]
        disp('Moving from start to approaching pick position...')
        executing_trajectory(joint_space_waypoints);

        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from approaching_pick_trvec[x,y,z] to the pick_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_pick_trvec[x,y,z] and the pick_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory_with_avoidance(approaching_pick_trvec, pick_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_pick_trvec[x,y,z] to the pick_trvec[x,y,z]
        disp('Moving from approaching pick to pick position ')
        executing_trajectory(joint_space_waypoints);

        % Attach the cylinder to the robot at the pick pose
        disp('Picking up the payload...');
        attachCylinder();

        % Lift the payload to avoid collision
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from pick_trvec[x,y,z] to the approaching_pick_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the pick_trvec[x,y,z] and the approaching_pick_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory_with_avoidance(pick_trvec, approaching_pick_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from pick_trvec[x,y,z] to the approaching_pick_trvec[x,y,z]
        disp('Lift payload, moving from pick to approaching pick position...')
        executing_trajectory(joint_space_waypoints);
        break;  
    end

    %% Transporting Payload
    disp('Transporting the payload...');
    while true
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from approaching_pick_trvec[x,y,z] to the approaching_drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_pick_trvec[x,y,z] and the approaching_drop_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory_with_avoidance(approaching_pick_trvec, approaching_drop_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_pick_trvec[x,y,z] to the approaching_drop_trvec[x,y,z]
        disp('Transport payload, moving from approaching pick to approaching drop position...')
        executing_trajectory(joint_space_waypoints);

        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from approaching_drop_trvec[x,y,z] to the drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_drop_trvec[x,y,z] and the drop_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory_with_avoidance(approaching_drop_trvec, drop_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_drop_trvec[x,y,z] to the
        % drop_trvec[x,y,z].
        disp('Moving from approaching drop to drop position...')
        executing_trajectory(joint_space_waypoints);
         
        % Dropping the payload at the drop pose
        disp('Dropping the payload....');
        detachCylinder();
        break;  
    end

    %% Returning to Home Configuration
    while true
        % Get the home position of the robot
        home_pose = getTransform(Px100.robot_model,Px100.homeConfig, 'px100/ee_gripper_link');
        home_trvec = tform2trvec(home_pose);

        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from drop_trvec[x,y,z] to the approaching_drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the drop_trvec[x,y,z] and the approaching_drop_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory_with_avoidance(drop_trvec, approaching_drop_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from drop_trvec[x,y,z] to the approaching_drop_trvec[x,y,z]
        disp('Moving from drop to approaching drop position...')
        executing_trajectory(joint_space_waypoints);
        
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from home_trvec[x,y,z] to the approaching_drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_drop_trvec[x,y,z] and the home_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory_with_avoidance(approaching_drop_trvec, home_trvec, MOVEMENT_THRESH);
        
        % Execute the trajectory from approaching_drop_trvec[x,y,z] to the home_trvec[x,y,z]
        disp('Moving from approaching drop to home position...')
        executing_trajectory(joint_space_waypoints);
        disp('Pick and place completed!')
        break;
    end
end

%% Helper functions I wrote
% Calculates a trajectory using linear interpolation from a given start and end position
function jsw = calculate_trajectory(start_trvec, end_trvec, movement_thresh)
    % Calculate number of waypoints needed
    num_waypoints = calculate_num_waypoints(start_trvec, end_trvec, movement_thresh);
    jsw = zeros(num_waypoints, 4);

    % Calculate joint angles at each waypoint
    for i = 1:num_waypoints
        % Calculate linear interpolation
        a = (i - 1) / (num_waypoints - 1);
        waypoint_trvec = start_trvec + a * (end_trvec - start_trvec);
        
        % Calculate pose and joint angles for waypoint
        waypoint_pose = get_exact_pose(waypoint_trvec);
        joint_angles = compute_aik(waypoint_pose);

        % Return joint angles
        jsw(i, :) = joint_angles;
    end
end

% Calculates a trajectory using linear interpolation from a given start and end position with obstacle avoidance
function jsw = calculate_trajectory_with_avoidance(start_trvec, end_trvec, movement_thresh)
    global USE_OBSTACLE Px100 pick_trvec obstacle_trvec;

    % If no obstacle, use regular calculate trajectory
    if ~USE_OBSTACLE
        jsw = calculate_trajectory(start_trvec, end_trvec, movement_thresh);
        return
    end

    % Check if payload is attached
    has_payload = is_payload_attached(Px100);

    % Calculate number of way points needed
    num_waypoints = calculate_num_waypoints(start_trvec, end_trvec, movement_thresh);

    % Check if path intersects with obstacle
    if path_intersects_obstacle(start_trvec, end_trvec, num_waypoints, has_payload, obstacle_trvec, pick_trvec)
        disp('Obstacle detected on path. Planning another path...')
        
        % Create a new via points to avoid the obstacle by moving up
        new_via_points = calculate_new_via_points(start_trvec, end_trvec, has_payload, obstacle_trvec, pick_trvec);
        extra_pick_vp = new_via_points(1, :);
        extra_drop_vp = new_via_points(2, :);

        % Split trajectory into 3 segments with taller via points
        segment1 = calculate_trajectory(start_trvec, extra_pick_vp, movement_thresh);
        segment2 = calculate_trajectory(extra_pick_vp, extra_drop_vp, movement_thresh);
        segment3 = calculate_trajectory(extra_drop_vp, end_trvec, movement_thresh);
        
        % Combine segments
        jsw = [segment1; segment2(2:end, :); segment3(2:end, :)];
    else
        % Obstacle not on path, calculate trajectory normally
        jsw = calculate_trajectory(start_trvec, end_trvec, movement_thresh);
    end

    % Checks if the robot or payload will hit the obstacle
    function intersects = path_intersects_obstacle(start_trvec, end_trvec, num_waypoints, has_payload, obstacle_trvec, pick_trvec)
        % Obstacle properties
        obstacle_radius = 0.025;
        obstacle_height = 0.1;
        obstacle_bottom_z = obstacle_trvec(3);
        obstacle_top_z = obstacle_bottom_z + obstacle_height;
        safety_margin = 0.05;
        effective_obstacle_radius = obstacle_radius + safety_margin;
    
        % Extra clearance when holding payload
        if has_payload
            % Payload properties
            payload_radius = 0.012;
            payload_height = 0.1;
            payload_offset = pick_trvec(3); % dist from gripper to payload bottom
            total_clearance = effective_obstacle_radius + payload_radius;

            % Check points along the path for collision
            for i = 1:num_waypoints
                % Calculate linear interpolation
                a = (i - 1) / (num_waypoints - 1);
                gripper_point = start_trvec + a * (end_trvec - start_trvec);
                
                % Calculate payload bounds
                payload_bottom_z = gripper_point(3) - payload_offset;
                payload_top_z = payload_bottom_z + payload_height;
                
                % Check if point is within the obstacle
                xy_dist = norm(gripper_point(1:2) - obstacle_trvec(1:2));
                z_overlap = (payload_bottom_z < obstacle_top_z) && (payload_top_z > obstacle_bottom_z);

                if (xy_dist < total_clearance) && z_overlap
                    intersects = true;
                    return;
                end
            end
        else
            gripper_radius = 0.02;
            total_clearance = effective_obstacle_radius + gripper_radius;

            % Check points along the path for collision
            for i = 1:num_waypoints
                % Calculate linear interpolation
                a = (i - 1) / (num_waypoints - 1);
                gripper_point = start_trvec + a * (end_trvec - start_trvec);
                
                % Check if point is within the obstacle
                xy_dist = norm(gripper_point(1:2) - obstacle_trvec(1:2));
                z_overlap = (gripper_point(3) >= 0) && (gripper_point(3) <= obstacle_height);
                
                % Collision detected
                if (xy_dist < total_clearance) && z_overlap
                    intersects = true;
                    return;
                end
            end
        end
        % No collisions
        intersects = false;
    end

    % Calculates 2 new via points higher than the start and end positions to avoid hitting the obstacle
    function via_points = calculate_new_via_points(start_trvec, end_trvec, has_payload, obstacle_trvec, pick_trvec)
        % Obstacle properties
        obstacle_height = 0.1;
        obstacle_bottom_z = obstacle_trvec(3);
        obstacle_top_z = obstacle_bottom_z + obstacle_height;

        % Payload properties 
        payload_offset = pick_trvec(3);
            
        % Strategy: Go over the obstacle with sufficient clearance
        vertical_clearance = 0.05;
        
        % Acccount for payload dimensions if holding payload
        if has_payload
            min_gripper_height = obstacle_top_z + vertical_clearance + payload_offset;
        else
            min_gripper_height = obstacle_top_z + vertical_clearance;
        end

        % Calculate 2 new via points higher than the start and end
        vp_start = [start_trvec(1), start_trvec(2), min_gripper_height];
        vp_end = [end_trvec(1), end_trvec(2), min_gripper_height];  
        via_points = [vp_start; vp_end];
    end
    
    % Checks if the robot is holding the payload
    function attached = is_payload_attached(Px100)
        try
            subtree(Px100.robot_model, 'cylinderBody');
            attached = true;
        catch
            attached = false;
        end
    end
end

% Calculates the number of waypoints needed from a given start and end position
function wps = calculate_num_waypoints(start_trvec, end_trvec, movement_thresh)
    distance = norm(end_trvec - start_trvec);
    wps = max(ceil(distance / (movement_thresh * 0.5)), 2);
end

%% Do not change any of the following functions below this line..........

% Helper functions....
% Function to execute a trajectory along the given waypoints while imposing joint limit constraints and movement constraints.
function executing_trajectory(waypoints)
    global Px100;

    % Defining joint limits for the robot's movements
    joint_limits = [
        -1.6, 1.53;  % Joint 1
        -1.68, 1.55; % Joint 2
        -1.68, 1.55; % Joint 3
        -1.86, 2.07  % Joint 4
    ];

    % Minimum allowed z position to prevent collisions
    MIN_Z_THRESH = 0.02;  % 0.02 m

    % Maximum allowed Cartesian distance between consecutive waypoints
    MOVEMENT_THRESH = 0.02;  % 0.02 m

    % Loop through the waypoints and move the robot along the trajectory
    for i = 1:size(waypoints, 1)
        % Applying joint limits to ensure the robot stays within the allowable joint range
        for j = 1:4
            waypoints(i, j) = max(joint_limits(j, 1), min(joint_limits(j, 2), waypoints(i, j)));
        end

        % Update the robot configuration to the current waypoint
        Px100.currentConfig(1:4) = waypoints(i, :);

        % Check for Environmental Collision
        isEnvColliding = checkRobotCollision();
        if isEnvColliding
            error('Collision detected with Obstacle Execution stopped.');
        end
        % Get the end-effector pose to check the robot's position
        eePose = getTransform(Px100.robot_model, Px100.currentConfig, 'px100/ee_gripper_link');
        eePosition = tform2trvec(eePose);

        % Check the Z position to prevent the robot from moving too low
        if eePosition(3) < MIN_Z_THRESH
            error('Z position constraint violated at waypoint %d. Execution stopped.', i);
        end

        % Check the distance between consecutive waypoints to avoid large jumps
        if i > 1
            prevEePose = getTransform(Px100.robot_model, [waypoints(i-1, :), Px100.currentConfig(5:end)], 'px100/ee_gripper_link');
            prevEePosition = tform2trvec(prevEePose);

            dist = norm(eePosition - prevEePosition);
            if dist > MOVEMENT_THRESH
                error('Cartesian distance between consecutive waypoints exceeds threshold at waypoint %d. Execution stopped.', i);
            end
        end

        % Display the robot's configuration in the simulation environment
        show(Px100.robot_model, Px100.currentConfig, 'PreservePlot', false, 'Collisions', 'on','Frames','off');
        drawnow;
        pause(0.02);
    end
end

%% Setting up simulation environment
function init_robot_sim(pick_trvec, drop_trvec, obstacle_trvec)
    global Px100 USE_OBSTACLE;
    Px100.robot_model = importrobot('../PincherX100/px100.urdf'); % Path to the URDF file
    Px100.robot_model.DataFormat = 'row';
    Px100.homeConfig = homeConfiguration(Px100.robot_model);
    Px100.currentConfig = Px100.homeConfig;

    % Display the robot in its home configuration
    figure;
    show(Px100.robot_model, Px100.homeConfig, 'PreservePlot', false, 'Collisions', 'on', 'Frames','off');
    hold on;

    % Initialize environment with platform and cylinder
    Px100.env = {};

    % Add platform
    platform = collisionBox(0.6, 1, 0.02);
    platform.Pose = trvec2tform([0, 0, -0.01]);
    Px100.env{1} = platform;
    % Add cylinder at pick pose
    cylinderRadius = 0.012;
    cylinderHeight = 0.1;
    % Set cylinder position based on pick_trvec
    cylinderX = pick_trvec(1);
    cylinderY = pick_trvec(2);
    cylinderZ = cylinderHeight / 2;  % Centered based on height

    % Add cylinder at pick pose
    cylinder = collisionCylinder(cylinderRadius, cylinderHeight);
    cylinder.Pose = trvec2tform([cylinderX, cylinderY, cylinderZ]); 
    Px100.env{2} = cylinder;
    % Check if obstacle should be added
    if USE_OBSTACLE
        obstacleRadius = 0.025;
        obstacleHeight = 0.1;
        obstacleX = obstacle_trvec(1);
        obstacleY = obstacle_trvec(2);
        obstacleZ = obstacleHeight / 2;

        obstacle = collisionCylinder(obstacleRadius, obstacleHeight);
        obstacle.Pose = trvec2tform([obstacleX, obstacleY, obstacleZ]); 
        Px100.env{3} = obstacle;
    else
        Px100.env{3} = [];  % No obstacle
    end
    % Add pick and drop markers
    add_markers(pick_trvec, drop_trvec);

    % Display environment objects
    for i = 1:length(Px100.env)
        if ~isempty(Px100.env{i})  % Skip empty obstacle entry
            show(Px100.env{i});
        end
    end
end

%% Add pick and drop markers 
function add_markers(pick_trvec, drop_trvec)
    global Px100;
    markerSize = 100; 
    pickPos = [pick_trvec(1), pick_trvec(2), pick_trvec(3) + 0.01]; 
    dropPos = [drop_trvec(1), drop_trvec(2), drop_trvec(3) + 0.01]; 

    % Plot pick marker
    scatter3(pickPos(1), pickPos(2), pickPos(3), markerSize, 'r', 'filled'); 

    % Plot drop marker 
    scatter3(dropPos(1), dropPos(2), dropPos(3), markerSize, 'b', 'filled'); 

    hold on;
end

%% Attach the cylinder to the robot
function attachCylinder()
    global Px100 pick_trvec;
    global Px100 drop_trvec;
    % Get the current end-effector position
    eePose = getTransform(Px100.robot_model, Px100.currentConfig, 'px100/ee_gripper_link');
    eePosition = tform2trvec(eePose);

    % Define a small tolerance for numerical errors in position comparison
    tolerance = 1e-2;  % 10 mm tolerance

    error = norm(eePosition - pick_trvec);
    % Display the error values
    disp('Position error (X, Y, Z):');
    disp(error);

    % Check if the gripper is at the pick pose within the tolerance
    if norm(error) > tolerance
        disp('Gripper is not at the pick pose. Cannot attach cylinder.');
        return;
    end

    % Proceed with attaching the cylinder
    cylinder = Px100.env{2};
    cylinderBody = rigidBody('cylinderBody');
    cylinderJoint = rigidBodyJoint('cylinderJoint', 'fixed');

    % Attach the cylinder to the gripper
    setFixedTransform(cylinderJoint, eePose \ cylinder.Pose);
    addCollision(cylinderBody, cylinder, inv(cylinder.Pose));
    cylinderBody.Joint = cylinderJoint;
    addBody(Px100.robot_model, cylinderBody, 'px100/ee_gripper_link');

    % Remove the cylinder from the environment
    Px100.env{2} = [];  

    % Refresh visualization
    clf; 
    show(Px100.robot_model, Px100.currentConfig, 'PreservePlot', false, 'Collisions', 'on', 'Frames', 'off'); 
    hold on;
    % Re-draw the remaining environment objects
    for i = 1:length(Px100.env)
        if ~isempty(Px100.env{i})
            show(Px100.env{i});
        end
    end


    % Re-draw markers
    add_markers(pick_trvec, drop_trvec);

    disp('Payload attached successfully.');
end

%% Detach the cylinder from the robot
function detachCylinder()
    global Px100;

    % Remove cylinder from robot
    removeBody(Px100.robot_model, 'cylinderBody');
    disp('Payload dropped successfully.');
    % Get the end-effector pose at the current configuration
    dropPose = getTransform(Px100.robot_model, Px100.currentConfig, 'px100/ee_gripper_link');
    cylinderRadius = 0.012;
    cylinderHeight = 0.1;

    % Create a new cylinder collision object at the drop pose
    cylinder = collisionCylinder(cylinderRadius, cylinderHeight);
    cylinder.Pose = trvec2tform([0.15, -0.10, cylinderHeight / 2]);

    % Add the cylinder back to the environment
    Px100.env{2} = cylinder;

    % Show the detached cylinder
    show(cylinder);
end

%% Function to get the exact 4X4 TF using only position [x, y, z] in Cartesian Space
function T = get_exact_pose(trvec)
    % This funciton generates a pose at the specified position with an
    % orientation such that z_e is parallel to z_0.
    % Extract x and y from the translation vector
    x = trvec(1);
    y = trvec(2);
    z = trvec(3);

    % Compute the angle around the Z-axis
    theta = atan2(y, x); 

    % Define the rotation matrix around Z-axis
    Rz = [cos(theta), -sin(theta), 0;
          sin(theta),  cos(theta), 0;
                0,          0,      1];

    % Create the 4x4 transformation matrix
    T = eye(4);
    T(1:3, 1:3) = Rz; 
    T(1:3, 4) = [x; y; z]; 
end

%% Function to Check Collision with env
function isEnvColliding = checkRobotCollision()
    global Px100 USE_OBSTACLE;

    % If obstacle is disabled, no collision check
    if ~USE_OBSTACLE
        isEnvColliding = false;
        return;
    end

    % Get the current robot configuration
    currentConfig = Px100.currentConfig;
    if isempty(Px100.env{3})
        isEnvColliding = false;
    else
        envObjects = {Px100.env{3}};  % Convert single obstacle to cell array
        [isEnvColliding, envCollisionDetails] = checkCollision(Px100.robot_model, currentConfig, envObjects,"SkippedSelfCollisions","parent");

        if isEnvColliding
            disp('Collision detected at the next waypoint with the obstacle!');
        end
    end
end

%% Get the current joint positions
function joint_positions = get_current_joint_positions()
    global Px100;
    joint_positions = Px100.currentConfig(1:4); % Current joint values
end
