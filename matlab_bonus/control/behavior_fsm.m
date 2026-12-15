function B = behavior_fsm(B, range, Xe, Ye, trk, ctrl, taskId)
%% behavior_fsm.m - decides which lane to follow, using sensor data only
% States: 0 LANE_KEEP | 1 RIGHT | 2 TO_LEFT | 3 LEFT | 4 TO_RIGHT | 5 STOP
if isempty(B)
    B.state = double(taskId == 2);
    B.path = struct('xs', 0, 'y0', trk.right_center_y, ...
                    'y1', trk.right_center_y, 'Lc', ctrl.Lc);
    B.hits = 0;
    return;
end
if B.state == 5, return; end
if Xe >= ctrl.stop_x || range < ctrl.estop_dist
    B.state = 5;  return;
end

% Debounce: count consecutive close readings, only while settled in a lane
if (B.state == 1 || B.state == 3) && range < ctrl.detect_dist
    B.hits = B.hits + 1;
else
    B.hits = 0;
end
trigger = B.hits >= ctrl.confirm_n;
done = Xe >= B.path.xs + ctrl.Lc && abs(Ye - B.path.y1) < 0.05;

switch B.state
    case 1
        if trigger, B = change(B, Xe, trk.left_center_y, 2); end
    case 3
        if trigger, B = change(B, Xe, trk.right_center_y, 4); end
    case 2
        if done, B.state = 3; end
    case 4
        if done, B.state = 1; end
end
end

function B = change(B, Xe, yTarget, newState)
B.path.y0 = lane_path(Xe, B.path);
B.path.y1 = yTarget;
B.path.xs = Xe;
B.state = newState;
B.hits = 0;
end
