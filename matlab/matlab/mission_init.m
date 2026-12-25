function st = mission_init(task, v_ref)
% MISSION_INIT  Initial state of the mission controller (port of MissionController in mission_core.py).
st.task = task;
if strcmp(task, 'task1'), st.known = [-0.2 0.2]; else, st.known = [-0.2 0.2 0.6]; end
sp = max(0, v_ref - 0.4);                 % speed schedule: faster -> look further, change lanes more gently
st.v_ref   = v_ref;
st.W       = 0.40;                        % lane width
st.Ld      = 0.5 + 1.0 * sp;              % pure-pursuit look-ahead [m]
st.D       = 1.0 + 2.5 * sp;              % length of a lane change [m]
st.trigger = 1.4 + 1.0 * sp;              % react to an obstacle closer than this [m]
st.w_max   = 2.0;  st.kp_v = 0.8;  st.ki_v = 0.5;  st.fresh = 0.30;
st.lane = 0;                              % 0 = right lane, 1 = left lane
st.state = 'WAIT';                        % WAIT, FOLLOW, CHANGE
st.change = [];                           % [x_start y_from y_to]
st.off = 0;  st.t_pos = -1e9;             % lateral correction from the camera
st.lane_heading = [];  st.t_lane = -1e9;
st.rho = [];  st.x_road = 0;              % road direction in the odometry frame, distance along the road
st.t_prev = [];  st.int_v = 0;
st.y_hat = 0;  st.y_L = 0;  st.mode = 'WAIT';
st.events = {};
end
