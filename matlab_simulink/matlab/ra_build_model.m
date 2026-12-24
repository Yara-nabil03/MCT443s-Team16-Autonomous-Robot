function ra_build_model()
% RA_BUILD_MODEL  Builds robotauto_sim.slx from the URDF, the same way our
% Chassis3 model was built from SolidWorks, then adds everything the URDF
% does not contain:
%   1. smimport('robotauto_solid.urdf')          -> bodies, meshes, joints
%   2. replace the placeholder inertias of the URDF with geometric ones
%   3. ground: 6-DOF joint (free body), infinite plane, contact forces
%      (sphere per tyre, sphere for the caster)
%   4. wheel joints torque-driven, encoders (angle + speed sensing)
%   5. wheel-speed PI (clamping anti-windup), inverse kinematics
%   6. Transform Sensor -> TRUE pose (only used to generate sensor data)
%   7. controller subsystem at 50 Hz: ra_controller (noise + filters +
%      mission), memories through Unit Delays
%   8. Road / tapes / boxes copied from Chassis3, logging, scopes
% Run once:  ra_build_model   (it overwrites robotauto_sim.slx)

here = fileparts(mfilename('fullpath'));           % ...\robotauto_solid\matlab
root = fileparts(here);                            % ...\robotauto_solid
addpath(here);
[p, c] = ra_params;  assignin('base', 'p', p);  assignin('base', 'c', c);
mdl  = 'robotauto_sim';
if bdIsLoaded(mdl), close_system(mdl, 0); end

%% 1. import the URDF
old = cd(fullfile(root, 'urdf'));
h = smimport('robotauto_solid.urdf', 'ModelName', mdl);
cd(old);
set_param(h, 'InitFcn', sprintf([ ...
    'mdlDir = fileparts(get_param(bdroot, ''FileName''));  %% ...\\robotauto_solid\n' ...
    'addpath(mdlDir);                                 %% meshes/*.STL\n' ...
    'addpath(fullfile(mdlDir, ''meshes''));             %% STL files found from any folder\n' ...
    'addpath(fullfile(mdlDir, ''matlab''));             %% ra_params, ra_controller, ...\n' ...
    'if ~exist(''ra_keep_c'', ''var'') || ~ra_keep_c\n' ...
    '    [p, c] = ra_params;\n' ...
    'else\n' ...
    '    c.task2_visible = double(c.task == 2);\n' ...
    '    c.obs_opacity   = c.task2_visible;\n' ...
    '    c.tape2_opacity = c.task2_visible;\n' ...
    'end\n' ...
    'rng(c.noise_seed);                               %% same noise sequence every run\n']));
set_param(h, 'Solver', 'daessc', 'MaxStep', '2e-3', 'RelTol', '1e-3', 'StopTime', 'c.T_stop');

% mesh filenames (meshes/ is added to MATLAB path in InitFcn)
fs = find_system(mdl, 'LookUnderMasks', 'all', 'RegExp', 'on', 'ReferenceBlock', '.*File Solid');
for i = 1:numel(fs)
    f = get_param(fs{i}, 'ExtGeomFileName');
    set_param(fs{i}, 'ExtGeomFileName', regexprep(f, '^.*meshes[/\\]', ''));
end
set_param([mdl '/lwheel_Link/Visual'], 'GraphicDiffuseColor', '[0.1 0.1 0.1]');
set_param([mdl '/rwheel_Link/Visual'], 'GraphicDiffuseColor', '[0.1 0.1 0.1]');
set_param([mdl '/base_link/Visual'],   'GraphicDiffuseColor', '[0.2 0.45 0.8]');
% the real car has only the front middle ultrasonic: hide the two side ones
set_param([mdl '/ultraleft_Link/Visual'], 'GraphicOpacity', '0');
set_param([mdl '/ulrright_Link/Visual'],  'GraphicOpacity', '0');

%% 2. inertias: the URDF has the same placeholder COM/inertia in every link
set_inertia(mdl, 'base_link', 1.0, stl_centroid(fullfile(root, 'meshes', 'base_link.STL')), ...
            box_I(1.0, [0.25 0.19 0.195]));
hw = p.wheel_w;  mw = 0.2;
Iw = [mw*(3*p.r^2 + hw^2)/12, mw*p.r^2/2, mw*(3*p.r^2 + hw^2)/12];   % solid cylinder, axis y
set_inertia(mdl, 'lwheel_Link', mw, [0 -hw/2 0], Iw);
set_inertia(mdl, 'rwheel_Link', mw, [0  hw/2 0], Iw);
small = {'camera_Link', 0.02; 'caster_Link', 0.03; 'ulrright_Link', 0.03; ...
         'ultraleft_Link', 0.03; 'ultramiddle_Link', 0.03};
for i = 1:size(small, 1)
    T = stlread(fullfile(root, 'meshes', [small{i,1} '.STL']));
    lo = min(T.Points);  hi = max(T.Points);
    set_inertia(mdl, small{i,1}, small{i,2}, (lo + hi)/2, box_I(small{i,2}, hi - lo));
end

%% 3. free body on the ground
W   = [mdl '/World'];
ph_b = get_param([mdl '/base_link'], 'PortHandles');
ln_b = get_param(ph_b.LConn(1), 'Line');
if ln_b ~= -1, delete_line(ln_b); end        % detach smimport World->base_link weld
st  = add([mdl '/Start pose'], 'sm_lib/Frames and Transforms/Rigid Transform', [-250 300]);
set_param(st, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', ...
    '[c.x0 - p.axle_in_base(1), -p.axle_in_base(2), -p.ground_z + 3e-4]');
dof = add([mdl '/6-DOF Joint'], 'sm_lib/Joints/6-DOF Joint', [-120 300]);
pc(W, 'R', 1, st, 'L', 1);  pc(st, 'R', 1, dof, 'L', 1);
pc(dof, 'R', 1, [mdl '/base_link'], 'L', 1);

pl = add([mdl '/Ground'], 'sm_lib/Curves and Surfaces/Infinite Plane', [-250 450]);
set_param(pl, 'GraphicType', 'None');      % the Road subsystem draws the floor
pc(W, 'R', 1, pl, 'L', 1);
load_system(fullfile(root, '..', 'Simscape', 'Chassis3.slx'));
tyreC  = 'Chassis3/Spatial Contact Force1';
ballC  = 'Chassis3/Spatial Contact Force2';
wheels = {'l_motor', 'Left tyre'; 'r_wheel', 'Right tyre'};
for i = 1:2
    j  = [mdl '/' wheels{i,1}];
    rt = add([mdl '/' wheels{i,2} ' centre'], 'sm_lib/Frames and Transforms/Rigid Transform', [350 100 + 250*i]);
    set_param(rt, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', '[0 0 p.wheel_w/2]');
    cy = add([mdl '/' wheels{i,2}], 'sm_lib/Body Elements/Spherical Solid', [480 100 + 250*i]);
    set_param(cy, 'SphereRadius', 'p.r', 'ExportEntireGeometry', 'on', ...
        'InertiaType', 'Custom', 'Mass', '1e-4', 'MomentsOfInertia', '[1e-8 1e-8 1e-8]', ...
        'GraphicType', 'None');
    cf = add_block(tyreC, [mdl '/' wheels{i,2} ' contact'], 'Position', [600 100+250*i 660 140+250*i]);
    set_param(cf, 'NormalTransitionRegionWidth', '5e-4', 'FrictionalCriticalVelocity', '1e-2');
    pc(j, 'R', 1, rt, 'L', 1);  pc(rt, 'R', 1, cy, 'R', 1);   % solid: R = frame, L = geometry
    pc(pl, 'R', 1, cf, 'L', 1); pc(cy, 'L', 1, cf, 'R', 1);
    % torque input, angle + speed sensing
    set_param(j, 'TorqueActuationMode', 'InputTorque', 'SensePosition', 'on', 'SenseVelocity', 'on');
end
sp = add([mdl '/Caster ball'], 'sm_lib/Body Elements/Spherical Solid', [480 700]);
set_param(sp, 'SphereRadius', '0.008', 'ExportEntireGeometry', 'on', 'InertiaType', 'Custom', ...
    'Mass', '1e-4', 'MomentsOfInertia', '[1e-8 1e-8 1e-8]', 'GraphicDiffuseColor', '[0.8 0.8 0.8]');
rb = add([mdl '/Caster ball centre'], 'sm_lib/Frames and Transforms/Rigid Transform', [350 700]);
set_param(rb, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', '[0 0 1e-4]');
cb = add_block(ballC, [mdl '/Caster contact'], 'Position', [600 700 660 740]);
set_param(cb, 'NormalTransitionRegionWidth', '5e-4', 'FrictionalCriticalVelocity', '1e-2');
pc([mdl '/caster'], 'R', 1, rb, 'L', 1);  pc(rb, 'R', 1, sp, 'R', 1);
pc(pl, 'R', 1, cb, 'L', 1);  pc(sp, 'L', 1, cb, 'R', 1);

%% 4-5. drive train: IK -> PI -> torque, encoders back
ik = mfun([mdl '/diff_drive_ik'], [900 -400], ...
    ['function wref = diff_drive_ik(cmd, p)' newline ...
     '% inverse kinematics: (v, w) -> wheel speeds [left; right] in rad/s' newline ...
     'wref = [(cmd(1) - cmd(2)*p.B/2)/p.r; (cmd(1) + cmd(2)*p.B/2)/p.r];' newline 'end'], {'p'});
sm = add([mdl '/Speed error'], 'simulink/Math Operations/Sum', [1050 -400]);
set_param(sm, 'Inputs', '+-');
pid = add([mdl '/Wheel PI'], 'simulink/Continuous/PID Controller', [1150 -400]);
set_param(pid, 'Controller', 'PI', 'P', 'p.Kp_w', 'I', 'p.Ki_w', 'LimitOutput', 'on', ...
    'UpperSaturationLimit', 'p.tau_max', 'LowerSaturationLimit', '-p.tau_max', ...
    'AntiWindupMode', 'clamping');
gs = add([mdl '/Axis signs'], 'simulink/Math Operations/Gain', [1280 -400]);
set_param(gs, 'Gain', '[-1; 1]', 'Multiplication', 'Element-wise(K.*u)');
dm = add([mdl '/Demux'], 'simulink/Signal Routing/Demux', [1380 -400]);
set_param(dm, 'Outputs', '2');
sc(ik, 1, sm, 1);  sc(sm, 1, pid, 1);  sc(pid, 1, gs, 1);  sc(gs, 1, dm, 1);
muxQ = add([mdl '/Encoder angles'], 'simulink/Signal Routing/Mux', [1600 -250]);
muxW = add([mdl '/Encoder speeds'], 'simulink/Signal Routing/Mux', [1600 -150]);
set_param(muxQ, 'Inputs', '2');  set_param(muxW, 'Inputs', '2');
gq = add([mdl '/Axis signs q'], 'simulink/Math Operations/Gain', [1700 -250]);
gw = add([mdl '/Axis signs w'], 'simulink/Math Operations/Gain', [1700 -150]);
set_param(gq, 'Gain', '[-1; 1]', 'Multiplication', 'Element-wise(K.*u)');
set_param(gw, 'Gain', '[-1; 1]', 'Multiplication', 'Element-wise(K.*u)');
for i = 1:2
    j  = [mdl '/' wheels{i,1}];
    tc = add([mdl sprintf('/Torque %d', i)], 'nesl_utility/Simulink-PS Converter', [1480 -450 + 60*i]);
    set_param(tc, 'Unit', 'N*m');
    sc(dm, i, tc, 1);  pc(tc, 'R', 1, j, 'L', 2);
    qc = add([mdl sprintf('/Angle %d', i)], 'nesl_utility/PS-Simulink Converter', [1500 -300 + 30*i]);
    wc = add([mdl sprintf('/Speed %d', i)], 'nesl_utility/PS-Simulink Converter', [1500 -200 + 30*i]);
    set_param(qc, 'Unit', 'rad');  set_param(wc, 'Unit', 'rad/s');
    pc(j, 'R', 2, qc, 'L', 1);  pc(j, 'R', 3, wc, 'L', 1);
    sc(qc, 1, muxQ, i);  sc(wc, 1, muxW, i);
end
sc(muxQ, 1, gq, 1);  sc(muxW, 1, gw, 1);  sc(gw, 1, sm, 2);

%% 6. true pose of the rear axle
ax = add([mdl '/Rear axle frame'], 'sm_lib/Frames and Transforms/Rigid Transform', [-120 600]);
set_param(ax, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', ...
    '[p.axle_in_base(1), p.axle_in_base(2), p.ground_z]');
pc([mdl '/base_link'], 'L', 1, ax, 'L', 1);
ts = add([mdl '/Transform Sensor'], 'sm_lib/Frames and Transforms/Transform Sensor', [0 600]);
set_param(ts, 'SenseX', 'on', 'SenseY', 'on', 'SenseQ', 'on');
pc(W, 'R', 1, ts, 'L', 1);  pc(ax, 'R', 1, ts, 'R', 1);
gp = mfun([mdl '/get_pose'], [300 900], ...
    ['function pose = get_pose(Q, x, y)' newline ...
     '% quaternion [w x y z] -> yaw;  pose = TRUE [X; Y; theta] of the rear axle' newline ...
     'yaw  = atan2(2*(Q(1)*Q(4) + Q(2)*Q(3)), 1 - 2*(Q(3)^2 + Q(4)^2));' newline ...
     'pose = [x; y; yaw];' newline 'end'], {});
units = {'1', 'm', 'm'};
for i = 1:3
    cv = add([mdl sprintf('/Pose %d', i)], 'nesl_utility/PS-Simulink Converter', [150 850 + 40*i]);
    set_param(cv, 'Unit', units{i});
    pc(ts, 'R', i + 1, cv, 'L', 1);  sc(cv, 1, gp, i);
end

%% 7. controller (50 Hz) with its memories
cs = add([mdl '/Controller 50 Hz'], 'simulink/Ports & Subsystems/Subsystem', [600 -400]);
delete_line(cs, 'In1/1', 'Out1/1');  delete_block([cs '/In1']);  delete_block([cs '/Out1']);
set_param(cs, 'TreatAsAtomicUnit', 'on', 'SystemSampleTime', 'c.dt_ctrl');
inN  = {'pose_true', 'wheel_angles', 'ms', 'ss', 'es'};
outN = {'cmd', 'ms_new', 'ss_new', 'es_new', 'y'};
fb = mfun([cs '/ra_controller'], [200 0], ...
    ['function [cmd, ms_new, ss_new, es_new, y] = ra_ctrl(pose_true, wheel_angles, ms, ss, es, p, c)' newline ...
     '% sensors + noise -> noise handling (estimator, filters) -> mission controller' newline ...
     '% (ra_controller.m runs in MATLAB because it draws random noise)' newline ...
     'coder.extrinsic(''ra_controller'');' newline ...
     'cmd = zeros(2,1); ms_new = zeros(12,1); ss_new = zeros(5,1); es_new = zeros(37,1); y = zeros(19,1);' newline ...
     '[cmd, ms_new, ss_new, es_new, y] = ra_controller(pose_true, wheel_angles, ms, ss, es, p, c);' newline 'end'], {'p', 'c'});
for i = 1:5
    b = add_block('simulink/Sources/In1', [cs '/' inN{i}], 'Position', [20 40*i 50 40*i+14]);
    sc(b, 1, fb, i);
    o = add_block('simulink/Sinks/Out1', [cs '/' outN{i}], 'Position', [450 40*i 480 40*i+14]);
    sc(fb, i, o, 1);
end
ud = {'ms memory', 'c.ls0', 3; 'ss memory', 'c.cs0', 4; 'es memory', 'c.es0', 5};
for i = 1:3
    u = add([mdl '/' ud{i,1}], 'simulink/Discrete/Unit Delay', [600 -150 + 70*i]);
    set_param(u, 'InitialCondition', ud{i,2}, 'SampleTime', 'c.dt_ctrl');
    sc(cs, ud{i,3} - 1, u, 1);  sc(u, 1, cs, ud{i,3});
end
sc(gp, 1, cs, 1);  sc(gq, 1, cs, 2);  sc(cs, 1, ik, 1);

%% 8. road, logging, scopes
rd = add_block('Chassis3/Road', [mdl '/Road'], 'Position', [-250 800 -150 860]);
close_system('Chassis3', 0);
pc(W, 'R', 1, getfullname(rd), 'L', 1);          % Road/World is already a Connection Port (LConn1)
tw = add([mdl '/ra_log'], 'simulink/Sinks/To Workspace', [900 -100]);
set_param(tw, 'VariableName', 'ra_log', 'SaveFormat', 'Array', 'SampleTime', 'c.dt_ctrl');
sc(cs, 5, tw, 1);
tp = add([mdl '/pose_log'], 'simulink/Sinks/To Workspace', [600 900]);
set_param(tp, 'VariableName', 'pose_log', 'SaveFormat', 'Array', 'SampleTime', 'c.dt_ctrl');
sc(gp, 1, tp, 1);
tt = add([mdl '/time_log'], 'simulink/Sources/Clock', [750 0]);
tl = add([mdl '/t_log'], 'simulink/Sinks/To Workspace', [900 0]);
set_param(tl, 'VariableName', 't_log', 'SaveFormat', 'Array', 'SampleTime', 'c.dt_ctrl');
sc(tt, 1, tl, 1);
s1 = add([mdl '/Select ultrasonic'], 'simulink/Signal Routing/Selector', [900 100]);
set_param(s1, 'InputPortWidth', '19', 'Indices', '[3 6 1]');
sc1 = add([mdl '/Ultrasonic scope'], 'simulink/Sinks/Scope', [1050 100]);
sc(cs, 5, s1, 1);  sc(s1, 1, sc1, 1);
s2 = add([mdl '/Select estimate'], 'simulink/Signal Routing/Selector', [900 200]);
set_param(s2, 'InputPortWidth', '19', 'Indices', '[9 11]');
sc2 = add([mdl '/Estimate scope'], 'simulink/Sinks/Scope', [1050 200]);
set_param(sc2, 'NumInputPorts', '2');
sc(cs, 5, s2, 1);  sc(s2, 1, sc2, 1);
s3 = add([mdl '/Select true Y'], 'simulink/Signal Routing/Selector', [900 300]);
set_param(s3, 'InputPortWidth', '3', 'Indices', '2');
sc(gp, 1, s3, 1);  sc(s3, 1, sc2, 2);

%% 9. organize top-level diagram into 4 clean subsystems
group_blocks(mdl, {'Rear axle frame','Transform Sensor','Pose 1','Pose 2','Pose 3','get_pose'}, ...
    'True Pose Sensor', 'white', {}, {'get_pose', 'pose_true'});

sCtrl = group_blocks(mdl, {'Controller 50 Hz','ms memory','ss memory','es memory'}, ...
    'Mission Controller & Sensor Fusion (50 Hz)', 'lightBlue', ...
    {'Controller 50 Hz:0', 'pose_true'; 'Controller 50 Hz:1', 'wheel_angles'}, ...
    {'Controller 50 Hz:0', 'cmd'; 'Controller 50 Hz:4', 'log_y'});

sIK = group_blocks(mdl, {'diff_drive_ik','Speed error','Wheel PI'}, ...
    'Inverse Kinematics & Wheel PI', 'orange', ...
    {'diff_drive_ik', 'cmd'; 'Speed error', 'wheel_speeds'}, ...
    {'Wheel PI', 'wheel_torques'});

scBlk = find_system(mdl, 'SearchDepth', 1, 'RegExp', 'on', 'ReferenceBlock', '.*Solver Configuration');
scName = get_param(scBlk{1}, 'Name');
plantNames = {'World','MechanismConfiguration',scName,'Start pose','6-DOF Joint','Ground','Road', ...
    'base_link','l_motor','lwheel_Link','r_wheel','rwheel_Link','caster','caster_Link', ...
    'camera','camera_Link','ultra_left','ultraleft_Link','ultramiddle','ultramiddle_Link', ...
    'ultra_r','ulrright_Link','Left tyre centre','Left tyre','Left tyre contact', ...
    'Right tyre centre','Right tyre','Right tyre contact','Caster ball centre','Caster ball', ...
    'Caster contact','True Pose Sensor','Axis signs','Demux','Torque 1','Torque 2', ...
    'Angle 1','Angle 2','Speed 1','Speed 2','Encoder angles','Encoder speeds', ...
    'Axis signs q','Axis signs w'};
sPlant = group_blocks(mdl, plantNames, 'Robot Multibody Plant & Road', 'green', ...
    {'Axis signs', 'wheel_torques'}, ...
    {'True Pose Sensor', 'pose_true'; 'Axis signs q', 'wheel_angles'; 'Axis signs w', 'wheel_speeds'});

sLog = group_blocks(mdl, {'ra_log','pose_log','time_log','t_log','Select ultrasonic', ...
    'Ultrasonic scope','Select estimate','Select true Y','Estimate scope'}, ...
    'Logging & Scopes', 'gray', ...
    {'ra_log', 'log_y'; 'pose_log', 'pose_true'}, {});

set_param(sCtrl,  'Position', [60  80 320 210]);
set_param(sIK,    'Position', [420 80 650 210]);
set_param(sPlant, 'Position', [760 60 1040 230]);
set_param(sLog,   'Position', [420 290 650 390]);
try
    Simulink.BlockDiagram.routeLine(find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line'));
catch
end
save_system(mdl, fullfile(root, [mdl '.slx']));
fprintf('Saved %s\n', fullfile(root, [mdl '.slx']));
end

% =====================================================================
function sub = group_blocks(mdl, names, newName, color, inRules, outRules)
before = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
hs = zeros(1, numel(names));
for i = 1:numel(names)
    hs(i) = get_param([mdl '/' names{i}], 'Handle');
end
Simulink.BlockDiagram.createSubsystem(hs);
after = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
created = setdiff(after, before);
subH = get_param(created{1}, 'Handle');
set_param(subH, 'Name', newName, 'BackgroundColor', color);
sub = getfullname(subH);
rename_ports(sub, 'Inport',  'DstBlock', 'DstPort', inRules);
rename_ports(sub, 'Outport', 'SrcBlock', 'SrcPort', outRules);
Simulink.BlockDiagram.arrangeSystem(sub);
end

function rename_ports(sub, ptype, blkField, portField, rules)
if isempty(rules), return, end
ports = find_system(sub, 'SearchDepth', 1, 'BlockType', ptype);
for i = 1:numel(ports)
    pc = get_param(ports{i}, 'PortConnectivity');
    if isempty(pc) || isempty(pc(1).(blkField)), continue, end
    peer = get_param(pc(1).(blkField)(1), 'Name');
    idx  = pc(1).(portField)(1);
    for r = 1:size(rules, 1)
        pat = rules{r, 1};
        if contains(pat, ':')
            tok = split(pat, ':');
            match = strcmp(peer, tok{1}) && idx == str2double(tok{2});
        else
            match = strcmp(peer, pat);
        end
        if match
            set_param(ports{i}, 'Name', rules{r, 2});
            break
        end
    end
end
end

function b = add(path, lib, xy)
b = add_block(lib, path, 'MakeNameUnique', 'on', 'Position', [xy, xy + [50 40]]);
b = getfullname(b);
end

function pc(a, sa, ia, b, sb, ib)
% physical (frame / PS) connection
ha = get_param(a, 'PortHandles');  hb = get_param(b, 'PortHandles');
pa = ha.([upper(sa) 'Conn']);  pb = hb.([upper(sb) 'Conn']);
sys = get_param(a, 'Parent');
if get_param(pa(ia), 'Line') ~= -1 && get_param(pb(ib), 'Line') == -1
    add_line(sys, pb(ib), pa(ia));        % start from the free port (branching)
else
    add_line(sys, pa(ia), pb(ib));
end
end

function sc(a, oa, b, ib)
% Simulink signal connection, in the parent system of b
ha = get_param(a, 'PortHandles');  hb = get_param(b, 'PortHandles');
add_line(get_param(b, 'Parent'), ha.Outport(oa), hb.Inport(ib), 'autorouting', 'on');
end

function b = mfun(path, xy, code, params)
b = add_block('simulink/User-Defined Functions/MATLAB Function', path, ...
              'Position', [xy, xy + [140 120]]);
b = getfullname(b);
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', b);
ch.Script = code;
for i = 1:numel(params)
    d = find(ch, '-isa', 'Stateflow.Data', 'Name', params{i});
    d.Scope = 'Parameter';
    d.Tunable = false;
end
end

function set_inertia(mdl, link, m, com, I)
blk = [mdl '/' link];
set_param([blk '/InertiaOriginTransform'], 'RotationMethod', 'None', 'TranslationMethod', 'None');
set_param([blk '/Inertia'], 'Mass', num2str(m), 'CenterOfMass', mat2str(com, 5), ...
    'MomentsOfInertia', mat2str(I, 5), 'ProductsOfInertia', '[0 0 0]');
end

function I = box_I(m, d)
I = m/12*[d(2)^2 + d(3)^2, d(1)^2 + d(3)^2, d(1)^2 + d(2)^2];
end

function c = stl_centroid(file)
% volume centroid of a closed triangle mesh (divergence theorem); falls
% back to the bounding-box centre if the mesh is not closed
T = stlread(file);  P = T.Points;  F = T.ConnectivityList;
a = P(F(:,1),:);  b = P(F(:,2),:);  d = P(F(:,3),:);
v = dot(a, cross(b, d, 2), 2)/6;
if abs(sum(v)) > 1e-9
    c = sum(v.*(a + b + d)/4, 1)/sum(v);
else
    c = (min(P) + max(P))/2;
end
lo = min(P); hi = max(P);
if any(c < lo | c > hi), c = (lo + hi)/2; end
end
