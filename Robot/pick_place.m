% Code for PincherX100 to perform pick-and-place task
global Px100;
global joint_positions pick_trvec drop_trvec approaching_pick_trvec approaching_drop_trvec;
global cam vidWriter;

%% VIDEO RECORDING SETUP
disp('Setting up webcam and video writer');
cam = webcam("Global Shutter Camera"); 
nominal_fps = 10; 

vidWriter = VideoWriter('pick_and_place_recording.avi', 'Motion JPEG AVI'); % Name of the recording by default pick_and_place_recording
vidWriter.FrameRate = nominal_fps;  
open(vidWriter);
disp('Recording started.');

z_const = 0.08; % Grabbing height of the object (0.08 or 0.09)
[pick_pose_base, drop_pose_base] = get_pick_and_place_position(cam, vidWriter); % Getting Pick and drop locations from the camera using the get_pick_and_place_position.m code
% Marker ID 1 - Pick Position
% Marker ID (2-5) - Drop Positon
% % If the markers are not visible to the camera, It will use these coordinates for the pick and drop
% pick_trvec  = [0.15, 0.10, 0.1]; % you can change these 
% drop_trvec  = [0.15, -0.10, 0.1]; % you can change these 

% Converting Pick and drop poses from camera frame to robot base frame (Don't edit this)
if ~isempty(pick_pose_base)
    pick_trvec  = [-pick_pose_base(2,4) + 0.15,  -pick_pose_base(1,4),  z_const];
end

if ~isempty(drop_pose_base)
    drop_trvec  = [-drop_pose_base(2,4) + 0.15,  -drop_pose_base(1,4),  z_const];
end

% Defining lifting and approaching poses by adding vertical offset to the pick and drop poses
% Define approaching poses (10 cm above the pick and drop poses)
approaching_pick_trvec = pick_trvec;
approaching_pick_trvec(3) = approaching_pick_trvec(3) + 0.1;

approaching_drop_trvec = drop_trvec;
approaching_drop_trvec(3) = approaching_drop_trvec(3) + 0.1;

% Setting port number 
Px100.DEVICENAME = 'COM3'; % check the com Port from your device manager
try 
    % Initializing the robot  (this opens the port & loads library)
    init_robot();

    % Defining thresholds and limits for the robot's movement
    min_z_thresh = Px100.MIN_Z_THRESH;  % Minimum Z threshold is set to 0.02 m
    movement_thresh = Px100.MOVEMENT_THRESH;  % Maximum movement distance is set to 0.05 m

    %% Reaching the Payload
    disp('Reaching the payload...');
    while true
        % Getting current joint positions from the robot,
        current_joint_positions = get_joint_pos();
        config = Px100.currentConfig;  % Start from home config
        for i = 1:4
            config(i).JointPosition = current_joint_positions(i);
        end
        current_pose = getTransform(Px100.robot_model, config, 'px100/ee_gripper_link');
        current_trvec = tform2trvec(current_pose);
        % Use this home configuration while returning back to home configuration after finishing the task
        home_trvec = current_trvec;
        
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from current_trvec[x,y,z] to the approaching_pick_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the current_trvec[x,y,z] and the approaching_pick_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.


        MOVEMENT_THRESH = 0.02; % max movement threshold between waypoints
        % See function below main for the calculate_trajectory function I created
        joint_space_waypoints = calculate_trajectory(current_trvec, approaching_pick_trvec, MOVEMENT_THRESH);
        
        % Execute the trajectory from current_trvec[x,y,z] to the approaching_pick_trvec[x,y,z]
        disp('Moving from start to approaching pick position...')
        executing_trajectory(joint_space_waypoints);
        
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from approaching_pick_trvec[x,y,z] to the pick_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_pick_trvec[x,y,z] and the pick_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory(approaching_pick_trvec, pick_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_pick_trvec[x,y,z] to the pick_trvec[x,y,z]
        disp('Moving from approaching pick to pick position...')
        executing_trajectory(joint_space_waypoints);
        
        % Close the gripper to pick the object
        disp('Picking up the payload...')
        closeGripper(true); 

        pause(0.5); % Waiting for the gripper to fully close
        capture_frame();

        % Lift the payload to avoid collision
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from pick_trvec[x,y,z] to the approaching_pick_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the pick_trvec[x,y,z] and the approaching_pick_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory(pick_trvec, approaching_pick_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from pick_trvec[x,y,z] to the approaching_pick_trvec[x,y,z]
        disp('Lift payload, moving from pick to approaching pick position...')
        executing_trajectory(joint_space_waypoints);
        break; % Exiting the loop after lifting the object
    end

    %% Transporting Payload
    disp('Transporting the payload...');
    while true
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from approaching_pick_trvec[x,y,z] to the approaching_drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the Inversekinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_pick_trvec[x,y,z] and the approaching_drop_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory(approaching_pick_trvec, approaching_drop_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_pick_trvec[x,y,z] to the approaching_drop_trvec[x,y,z]
        disp('Transport payload, moving from approaching pick to approaching drop position...')
        executing_trajectory(joint_space_waypoints);

        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from approaching_drop_trvec[x,y,z] to the drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_drop_trvec[x,y,z] and the drop_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory(approaching_drop_trvec, drop_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_drop_trvec[x,y,z] to the drop_trvec[x,y,z]
        disp('Moving from approaching drop to drop position...')
        executing_trajectory(joint_space_waypoints);

        % Opening the gripper to release the object
        disp('Dropping the payload....');
        closeGripper('false');  
        pause(0.02); % Waiting for the gripper to fully open
        capture_frame();
        break; % Exiting the loop after dropping the object
    end

    %% Returning to Home Configuration
    disp('Returning to home configuration...');
    while true
        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from drop_trvec[x,y,z] to the approaching_drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the drop_trvec[x,y,z] and the approaching_drop_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory(drop_trvec, approaching_drop_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from drop_trvec[x,y,z] to the approaching_drop_trvec[x,y,z]
        disp('Moving from drop to approaching drop position...')
        executing_trajectory(joint_space_waypoints);

        % Calculate the no of waypoints required considering the given constraints.
        % Use linear interpolation to plan the trajectory from home_trvec[x,y,z] to the approaching_drop_trvec[x,y,z].
        % Use the function compute_aik.m from Step 1 to compute the inverse kinematics to get the joint config of each and every
        % waypoint in between and store the joint configs of all those waypoints as "joint_space_waypoints" n x 4 matrix.
        % The input should the approaching_drop_trvec[x,y,z] and the home_trvec[x,y,z]. The output should be "joint_space_waypoints" n x 4 matrix.
        joint_space_waypoints = calculate_trajectory(approaching_drop_trvec, home_trvec, MOVEMENT_THRESH);

        % Execute the trajectory from approaching_drop_trvec[x,y,z] to the home_trvec[x,y,z]
        disp('Moving from approaching drop to home position...')
        executing_trajectory(joint_space_waypoints);
        disp('Pick and place complete!')
        break; % Exiting the loop after reaching home configuration
    end

    disp("Task Performed");
    cleanup_robot();
    
catch ME
    % ERROR PATH: ALWAYS CLEAN UP PORT & LIBRARY 
    disp('ERROR during pick-and-place. Cleaning up port and library...');
    cleanup_robot();
    rethrow(ME); 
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

% Calculates the number of waypoints needed from a given start and end position
function wps = calculate_num_waypoints(start_trvec, end_trvec, movement_thresh)
    distance = norm(end_trvec - start_trvec);
    wps = max(ceil(distance / (movement_thresh * 0.5)), 2);
end

%% Functions ( Don't change the given functions)
% Function for recording
function capture_frame()
    global cam vidWriter;
    if isempty(cam) || isempty(vidWriter)
        return;
    end
    img = snapshot(cam);
    writeVideo(vidWriter, img);
end

% Executing the Trajectory
function executing_trajectory(joint_space_waypoints)
    global Px100;

    N = size(joint_space_waypoints, 1);  % Getting the number of waypoints
    
    for i = 2:N
        % Setting the joint positions for each waypoint
        val = set_joint_pos(joint_space_waypoints(i,:));

        while (true)
            % Checking if the position has been successfully set
            if (val)
                break;  % Exiting the loop if the joint positions are set correctly
            else
                continue;  % Retrying if the joint positions were not set
            end
        end
        capture_frame();
        pause(0.05);  % Small Pause before moving to the next waypoint
    end   
end

% Function to get the exact 4X4 TF using only position [x, y, z] in Cartesian Space
function T = get_exact_pose(trvec)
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

% Close the port, cam and unloads the library
function cleanup_robot()
    global Px100 lib_name cam vidWriter;

    % Stop recording safely
    if exist('vidWriter','var') && ~isempty(vidWriter)
        try
            close(vidWriter);
        catch
        end
    end

    if exist('cam','var') && ~isempty(cam)
        try
            clear cam;
        catch
        end
    end

    % Close port if it exists
    if ~isempty(Px100) && isfield(Px100,'port_num')
        try
            closePort(Px100.port_num);
        catch
        end
    end

    % Unload library if loaded
    if exist('lib_name','var') && ~isempty(lib_name)
        try
            if libisloaded(lib_name)
                unloadlibrary(lib_name);
            end
        catch
        end
    end
end