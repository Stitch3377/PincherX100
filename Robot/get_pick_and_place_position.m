%% Don't change this function.

%% This function is used to get the pick and drop positions for the task using the overhead Camera. 
% Marker ID 1 - Pick position which is placed on top of the object
% Marker ID 2-5 - Drop position 

function [pick_pose_base, drop_pose_base] = get_pick_and_place_position(cam, vidWriter)

    % Camera Intrinsics
    focalLength = [1.216559003635634e+03,1.216896827260036e+03];  
    principalPoint = [6.454897116421381e+02,3.635108939988407e+02];
    radialDistortion = [-0.442824328426036, 0.241350822653340];
    imageSize = [720, 1280];

    % Create camera parameters object
    cameraParams = cameraIntrinsics(focalLength, principalPoint, imageSize, ...
        'RadialDistortion', radialDistortion);

    % Tag sizes 
    baseDropTagSize = 0.020;   % Base and Drop markers: 2 cm
    pickTagSize     = 0.010;   % Pick marker: 1 cm

    % Marker IDs
    baseMarkerID = 0;   % Base marker ID
    pickMarkerID = 1;   % Pick position marker ID

    % Ask user for SYSTEM number

    validSystems = [1 2 3];
    systemNo = input('Enter the SYSTEM number (1, 2, or 3): ');
    while ~ismember(systemNo, validSystems)
        fprintf('Invalid system number. Please enter 1, 2, or 3.\n');
        systemNo = input('Enter the SYSTEM number (1, 2, or 3): ');
    end

    switch systemNo
        case 1
            T_base_cam_stored = [ -0.9930   -0.0062   -0.1178   -0.0450; ...
                                   0.0141   -0.9977   -0.0669    0.0006; ...
                                  -0.1171   -0.0681    0.9908    0.6090; ...
                                        0         0         0    1.0000 ];
        case 2
            T_base_cam_stored = [ -0.9995   -0.0309    0.0060   -0.0175; ...
                                   0.0307   -0.9990   -0.0329   -0.0300; ...
                                   0.0070   -0.0327    0.9994    0.5481; ...
                                        0         0         0    1.0000 ];
        case 3
            T_base_cam_stored = [ -0.9778   -0.0090    0.2094    0.0188; ...
                                   0.0156   -0.9994    0.0295   -0.0087; ...
                                   0.2090    0.0321    0.9774    0.5451; ...
                                        0         0         0    1.0000 ];
    end

    fprintf('Using calibration for SYSTEM %d:\n', systemNo);
    disp(T_base_cam_stored);

    % Ask user for DROP marker ID

    validDropIDs = 2:5;
    dropMarkerID = input('Enter the DROP marker ID (integer between 2 and 5): ');
    while ~ismember(dropMarkerID, validDropIDs)
        fprintf('Invalid ID. Please enter a value between 2 and 5.\n');
        dropMarkerID = input('Enter the DROP marker ID (integer between 2 and 5): ');
    end
    fprintf('Using marker ID %d as DROP marker.\n', dropMarkerID);


    % Detect Pick and Drop Markers

    disp('Ensure pick (ID 1, size 0.01 m) and chosen drop marker (ID 2–5, size 0.02 m) are in view. Press Enter...');
    pause;

    pick_pose_base = [];
    drop_pose_base = [];

    while isempty(pick_pose_base) || isempty(drop_pose_base)
        I = snapshot(cam);

        % Detect PICK marker
        [ids_pick, locs_pick, poses_pick] = readAprilTag(I, "tag36h11", cameraParams, pickTagSize);

        % Detect BASE + DROP marker
        [ids_big, locs_big, poses_big] = readAprilTag(I, "tag36h11", cameraParams, baseDropTagSize);

        % PICK marker (ID 1, size 0.01 m)
        if any(ids_pick == pickMarkerID)
            pickIdx = find(ids_pick == pickMarkerID, 1, 'first');
            pickPose = poses_pick(pickIdx);
            T_pick_cam = [pickPose.R, pickPose.Translation'; 0, 0, 0, 1];
            pick_pose_base = inv(T_base_cam_stored) * T_pick_cam;
            disp('Pick marker detected (ID 1).');
            disp(pick_pose_base);
        end

        %  DROP marker 
        if any(ids_big == dropMarkerID)
            dropIdx = find(ids_big == dropMarkerID, 1, 'first');
            dropPose = poses_big(dropIdx);
            T_drop_cam = [dropPose.R, dropPose.Translation'; 0, 0, 0, 1];
            drop_pose_base = inv(T_base_cam_stored) * T_drop_cam;
            fprintf('Drop marker detected (ID %d).\n', dropMarkerID);
            disp(drop_pose_base);
        end

        % Annotation for visualization
  
        I_annot = I;

        for i = 1:length(ids_pick)
            loc = locs_pick(:, :, i);
            I_annot = insertShape(I_annot, "polygon", loc, ...
                'LineWidth', 4, 'Color', 'yellow');
            center = mean(loc, 1);
            I_annot = insertText(I_annot, center, ...
                sprintf('PICK ID: %d', ids_pick(i)), ...
                'FontSize', 20, 'BoxColor', 'yellow', 'BoxOpacity', 0.8);
        end

        % Annotate BASE + DROP detections (green for base, red for drop)
        for i = 1:length(ids_big)
            tagID = ids_big(i);

            if tagID == pickMarkerID
                continue;
            end

            loc = locs_big(:, :, i);

            if tagID == baseMarkerID
                % Base marker: green
                color = 'green';
                label = sprintf('BASE ID: %d', tagID);
            elseif tagID == dropMarkerID
                % Drop marker: red
                color = 'red';
                label = sprintf('DROP ID: %d', tagID);
            else
                color = 'cyan';
                label = sprintf('ID: %d', tagID);
            end

            I_annot = insertShape(I_annot, "polygon", loc, ...
                'LineWidth', 4, 'Color', color);
            center = mean(loc, 1);
            I_annot = insertText(I_annot, center, label, ...
                'FontSize', 20, 'BoxColor', color, 'BoxOpacity', 0.8);
        end
        
        % Write multiple frames to the video
        for k = 1:20
            writeVideo(vidWriter, I_annot);
        end

        % Break if BOTH pick and drop markers are detected
        if ~isempty(pick_pose_base) && ~isempty(drop_pose_base)
            disp('Both pick and drop markers detected successfully.');
            break;
        end

        pause(0.1);
    end

end