%% 云台级联双环：角度环 × 速度环 = 2×2 组合对比（块名全中文）
% A: 角度PID + 速度PID      （经典方案，基线）
% B: 角度SMC + 速度PID      （只换外环）
% C: 角度PID + 速度SMC      （只换内环）
% D: 角度SMC + 速度SMC      （双环都换）
%
% 对象： J*theta_ddot = u - b*omega - Tf*sign(omega) + dist
% 2.0 s 加 0.8 N·m 常值扰动，看四条支路怎么恢复

clear; clc;

mdl = 'gimbal_cascade_pid_vs_smc';
if bdIsLoaded(mdl), bdclose(mdl); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);

P.R2D = 57.2958;                     % 1 rad = R2D deg
P.J = 0.014; P.b = 0.02; P.Tf = 0.01; P.umax = 3.0;
P.ref = 90; P.dist = 0.8; P.wmax = 600;

P.aKp = 8;                                       % 角度环 P
P.aC = 8; P.aK = 8; P.aEps = 4; P.aPhi = 1.5;    % 角度环 SMC
P.vKp = 0.0244; P.vKi = 0.49;                    % 速度环 PI
P.vK = 0.0244; P.vC = 15; P.vEps = 0.25; P.vPhi = 60; P.vImax = 5;
P.tdist = 2;                                     % 扰动时刻

% ---------------- 输入 ----------------
add_block('simulink/Sources/Step', [mdl '/参考角度'], ...
    'Position',[20 60 50 90], 'Time','0','Before','0','After',num2str(P.ref));
add_block('simulink/Sources/Step', [mdl '/扰动力矩'], ...
    'Position',[20 1240 50 1270], ...
    'Time',num2str(P.tdist),'Before','0','After',num2str(P.dist));

branches = {
    'A', 'PID', 'PID', '双 PID'
    'B', 'SMC', 'PID', '角度 SMC'
    'C', 'PID', 'SMC', '速度 SMC'
    'D', 'SMC', 'SMC', '双 SMC'
};

for n = 1:size(branches,1)
    add_branch(mdl, branches{n,1}, 40 + (n-1)*310, branches{n,2}, branches{n,3}, P);
end

% ---------------- 示波器（4 路输入）----------------
mk_scope(mdl, '角度波形', [1100 60 1140 100]);
mk_scope(mdl, '速度波形', [1100 400 1140 440]);
mk_scope(mdl, '力矩波形', [1100 740 1140 780]);

for n = 1:4
    tag = branches{n,1};
    pn = [tag '-'];
    add_line(mdl, [pn '角度积分/1'],   ['角度波形/' num2str(n)], 'autorouting','on');
    add_line(mdl, [pn '角速度积分/1'], ['速度波形/' num2str(n)], 'autorouting','on');
    add_line(mdl, [pn '速度环/1'],     ['力矩波形/' num2str(n)], 'autorouting','on');
end

% ---------------- 求解器 ----------------
set_param(mdl, 'Solver','FixedStepDiscrete', 'FixedStep','1e-3', 'StopTime','4');
save_system(mdl, [mdl '.slx']);
fprintf('模型已保存：%s.slx\n', mdl);

% ---------------- 运行 ----------------
out = sim(mdl);
t   = out.thA.Time;

R = struct();
for n = 1:size(branches,1)
    tag = branches{n,1};
    R.(tag).name = branches{n,4};
    R.(tag).th   = out.(['th' tag]).Data;
    R.(tag).w    = out.(['w'  tag]).Data;
    R.(tag).u    = out.(['u'  tag]).Data;
end

fprintf('\n======================== 指标对比 ========================\n');
fprintf('%-10s %8s %8s %9s %9s\n','方案','超调%','调节s','扰动峰值°','恢复s');
for n = 1:size(branches,1)
    tag = branches{n,1};
    m = metrics(t, R.(tag).th, R.(tag).u, P.ref, 3, P.tdist);
    fprintf('%-10s %8.2f %8.3f %9.3f %9.3f\n', ...
        R.(tag).name, m.os, m.ts, m.dmax, m.trec);
end
fprintf('==========================================================\n');

% ---------------- 画图 ----------------
fig = figure('Position',[80 40 1300 1000],'Color','w','Visible','off');
cl = lines(4);

subplot(4,1,1); hold on; grid on;
for n=1:4, tag=branches{n,1}; plot(t, R.(tag).th,'LineWidth',1.4,'Color',cl(n,:)); end
yline(P.ref,'k--');
ylabel('角度 (deg)'); legend(branches(:,4),'Location','southeast');
title('级联双环：角度环 × 速度环 2×2 组合');
ylim([0 100]);

subplot(4,1,2); hold on; grid on;
for n=1:4, tag=branches{n,1}; plot(t, R.(tag).w,'LineWidth',1.2,'Color',cl(n,:)); end
ylabel('角速度 (deg/s)'); ylim([-80 620]);

subplot(4,1,3); hold on; grid on;
for n=1:4, tag=branches{n,1}; plot(t, R.(tag).u,'LineWidth',1.0,'Color',cl(n,:)); end
yline(P.umax,'r:'); yline(-P.umax,'r:');
ylabel('力矩 (N\cdotm)'); legend(branches(:,4),'Location','southeast');

subplot(4,1,4); hold on; grid on;
for n=1:4, tag=branches{n,1}; plot(t, P.ref - R.(tag).th,'LineWidth',2.0,'Color',cl(n,:)); end
xlim([P.tdist-0.1 P.tdist+0.8]); ylim([-1.2 0.3]);
xlabel('时间 (s)'); ylabel('误差 (deg)');
title('2.0 s 加 0.8 N\cdotm 扰动：误差放大（SMC 在角度环时几乎不动）');
legend(branches(:,4),'Location','southeast');

exportgraphics(fig, 'cascade_pid_vs_smc.png', 'Resolution', 150);
fprintf('图已保存：cascade_pid_vs_smc.png\n');

% ================= 局部函数 =================
function mk_scope(mdl, name, pos)
    add_block('simulink/Sinks/Scope', [mdl '/' name], 'Position', pos);
    set_param([mdl '/' name], 'NumInputPorts', '4');
end

function add_branch(mdl, tag, y0, angT, velT, P)
    yc = y0 + 120;
    p  = [mdl '/' tag '-'];
    pn = [tag '-'];

    add_block('simulink/Math Operations/Sum', [p '角度误差'], ...
        'Position',[120 yc-22 140 yc+22], 'Inputs','+-');
    add_block('simulink/Math Operations/Sum', [p '速度误差'], ...
        'Position',[360 yc-22 380 yc+22], 'Inputs','+-');
    add_block('simulink/Math Operations/Sum', [p '力矩合成'], ...
        'Position',[640 yc-70 660 yc+70], 'Inputs','++--');
    add_block('simulink/Math Operations/Gain', [p '惯量倒数'], ...
        'Position',[700 yc-15 730 yc+15], 'Gain', num2str(P.R2D/P.J));
    add_block('simulink/Discrete/Discrete-Time Integrator', [p '角速度积分'], ...
        'Position',[770 yc-20 800 yc+20], ...
        'IntegratorMethod','Forward Euler', 'SampleTime','-1');
    add_block('simulink/Discrete/Discrete-Time Integrator', [p '角度积分'], ...
        'Position',[850 yc-20 880 yc+20], ...
        'IntegratorMethod','Forward Euler', 'SampleTime','-1');
    add_block('simulink/Math Operations/Sign', [p '摩擦符号'], ...
        'Position',[770 yc+80 800 yc+110]);
    add_block('simulink/Math Operations/Gain', [p '摩擦系数'], ...
        'Position',[700 yc+85 730 yc+105], 'Gain', num2str(P.Tf));
    add_block('simulink/Math Operations/Gain', [p '阻尼系数'], ...
        'Position',[700 yc+145 730 yc+175], 'Gain', num2str(P.b/P.R2D));

    add_block('simulink/User-Defined Functions/MATLAB Function', [p '角度环'], ...
        'Position',[180 yc-45 260 yc+45]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [p '速度环'], ...
        'Position',[420 yc-45 500 yc+45]);

    set_chart(mdl, [tag '-角度环'], ang_txt(angT, P));
    set_chart(mdl, [tag '-速度环'], vel_txt(velT, P));

    add_block('simulink/Sinks/To Workspace', [p '角度记录'], ...
        'Position',[950 yc-30 1010 yc-10], ...
        'VariableName',['th' tag], 'SaveFormat','Timeseries');
    add_block('simulink/Sinks/To Workspace', [p '速度记录'], ...
        'Position',[950 yc+10 1010 yc+30], ...
        'VariableName',['w' tag], 'SaveFormat','Timeseries');
    add_block('simulink/Sinks/To Workspace', [p '力矩记录'], ...
        'Position',[560 yc-115 610 yc-95], ...
        'VariableName',['u' tag], 'SaveFormat','Timeseries');

    L = @(a,b) add_line(mdl, a, b, 'autorouting','on');
    L('参考角度/1',       [pn '角度误差/1']);
    L([pn '角度积分/1'],  [pn '角度误差/2']);
    L([pn '角度误差/1'],  [pn '角度环/1']);
    L([pn '角速度积分/1'],[pn '角度环/2']);
    L([pn '角度环/1'],    [pn '速度误差/1']);
    L([pn '角速度积分/1'],[pn '速度误差/2']);
    L([pn '速度误差/1'],  [pn '速度环/1']);
    L([pn '速度环/1'],    [pn '力矩合成/1']);
    L('扰动力矩/1',       [pn '力矩合成/2']);
    L([pn '摩擦系数/1'],  [pn '力矩合成/3']);
    L([pn '阻尼系数/1'],  [pn '力矩合成/4']);
    L([pn '力矩合成/1'],  [pn '惯量倒数/1']);
    L([pn '惯量倒数/1'],  [pn '角速度积分/1']);
    L([pn '角速度积分/1'],[pn '角度积分/1']);
    L([pn '角速度积分/1'],[pn '摩擦符号/1']);
    L([pn '摩擦符号/1'],  [pn '摩擦系数/1']);
    L([pn '角速度积分/1'],[pn '阻尼系数/1']);
    L([pn '角度积分/1'],  [pn '角度记录/1']);
    L([pn '角速度积分/1'],[pn '速度记录/1']);
    L([pn '速度环/1'],    [pn '力矩记录/1']);
end

function set_chart(mdl, name, code)
    rt = sfroot;
    ch = rt.find('-isa','Stateflow.EMChart','-and','Path',[mdl '/' name]);
    ch.Script = code;
end

function s = ang_txt(t, P)
    if strcmp(t,'PID')
        s = sprintf(['function wc = fcn(e,w)\n%%#codegen\n' ...
            'Kp=%g; wmax=%g;\nwc = Kp*e;\nwc = max(-wmax,min(wmax,wc));\nend\n'], ...
            P.aKp, P.wmax);
    else
        s = sprintf(['function wc = fcn(e,w)\n%%#codegen\n' ...
            'C=%g; K=%g; eps=%g; phi=%g; wmax=%g;\n' ...
            'de = -w;\ns = de + C*e;\n' ...
            'wc = K*s + eps*tanh(s/phi);\nwc = max(-wmax,min(wmax,wc));\nend\n'], ...
            P.aC, P.aK, P.aEps, P.aPhi, P.wmax);
    end
end

function s = vel_txt(t, P)
    if strcmp(t,'PID')
        s = sprintf(['function u = fcn(e,w)\n%%#codegen\n' ...
            'persistent I\nif isempty(I), I=0; end\n' ...
            'Kp=%g; Ki=%g; dt=1e-3; umax=%g;\n' ...
            'u0 = Kp*e + I;\n' ...
            'if abs(u0) < umax\n    I = I + Ki*e*dt;\nend\n' ...
            'I = max(-umax,min(umax,I));\n' ...
            'u = Kp*e + I;\nu = max(-umax,min(umax,u));\nend\n'], ...
            P.vKp, P.vKi, P.umax);
    else
        s = sprintf(['function u = fcn(e,w)\n%%#codegen\n' ...
            'persistent I\nif isempty(I), I=0; end\n' ...
            'K=%g; C=%g; eps=%g; phi=%g; dt=1e-3; umax=%g; Imax=%g;\n' ...
            'if abs(e) < 50\n    I = I + e*dt;\nend\n' ...
            'I = max(-Imax,min(Imax,I));\n' ...
            's = e + C*I;\n' ...
            'u = K*s + eps*tanh(s/phi);\n' ...
            'u = max(-umax,min(umax,u));\nend\n'], ...
            P.vK, P.vC, P.vEps, P.vPhi, P.umax, P.vImax);
    end
end

function m = metrics(t, y, u, ref, t0, td)
    m.os  = max(0,(max(y)-ref)/ref*100);
    idx   = find(abs(y-ref) > 0.02*ref, 1, 'last');
    if isempty(idx), m.ts = 0; else, m.ts = t(idx); end
    m.ess = ref - y(end);
    sel   = t >= t0;
    m.rip = max(u(sel)) - min(u(sel));
    sd    = t >= td;
    m.dmax = max(abs(ref - y(sd)));
    ii = find(sd & abs(ref - y) > 0.5, 1, 'last');
    if isempty(ii), m.trec = 0; else, m.trec = t(ii) - td; end
end
