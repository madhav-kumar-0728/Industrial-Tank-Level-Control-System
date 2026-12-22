function results = tank_demo(useSimulink,playTank)
% TANK_DEMO   Run this file. Use tank_demo(false) for MATLAB alone.
% tank_demo(true,false) skips animation. R = tank_demo returns all signals.
if nargin < 1, useSimulink = ~isempty(ver('simulink')); end
if nargin < 2, playTank = true; end

% Experiment settings. Change one at a time and repeat.
p.Ts = 0.1;                 % sample period, seconds
p.stop = 360;               % duration
p.h0 = 36;                  % starting height, cm
p.target = 64;              % setpoint after 10 s, cm
p.change = 10;
p.disturb = 160;
p.load = 0.8;               % additional withdrawal, litres per second
p.noise = 300;              % transmitter ripple starts here
p.litresPerCm = 2;          % 0.20 m^2 tank, 100 cm high
p.c = 0.20;                 % drain flow = c * sqrt(level in cm)
p.bias = p.c*sqrt(p.h0);
p.qmax = 3;                 % pump limit in L/s
p.pumpTau = 1.5;            % pump time constant in seconds
p.Tf = 1;                   % derivative filter time constant in seconds
p.low = 20; p.high = 80;    % alarm thresholds in cm
assert(p.target>p.h0 && p.target<80 && p.load>=0, ...
    'Use an upward step below 80 cm and nonnegative demand.');

% Same P and I gains where enabled. Set Kd to zero for PI.
%       Kp    Ki      Kd   Kaw
G = [   0.40  0       0    0       % P
        0.40  0.012   0    0.04    % PI with anti-windup
        0.40  0.012   0.5  0.04    % filtered PID with anti-windup
        0.40  0.012   0    0    ]; % PI without anti-windup
names = {'P','PI','PID','PI without AW'};
t = (0:p.Ts:p.stop)';
data = zeros(length(t),10,4);
M = zeros(4,8);
for j = 1:4
    data(:,:,j) = tank_sim(p,G(j,:),p.target);
    M(j,:) = score(t,data(:,:,j),p);
end
cols = {'Rise_s','Overshoot_pct','Settle_s','MaxDip_cm','Recovery_s', ...
        'ErrorBeforeNoise_cm','IAE_cm_s','CommandTV_Lps'};
scores = array2table(M,'VariableNames',cols,'RowNames',names);
disp(scores);
fprintf('NaN means the specified band or threshold was not reached in time.\n');
writetable(scores,'performance.csv','WriteRowNames',true);
signals = {'Target_cm','Level_cm','Reading_cm','Command_Lps','Inlet_Lps', ...
           'Outlet_Lps','Integral_Lps','Request_Lps','Low','High'};
writetable(array2table([t data(:,:,2)],'VariableNames',[{'Time_s'} signals]), ...
           'PI_trace.csv');
results = struct;
results.time = t; results.signals = signals; results.data = data;
results.settings = p; results.gains = G; results.modes = names;
results.scores = scores; results.verified = false;
plotResults(t,data,p);

% Two separate virtual alarm tests with PI. The alarms only indicate level.
lowTest = tank_sim(p,G(2,:),15);
highTest = tank_sim(p,G(2,:),85);
assert(any(lowTest(:,9)) && any(highTest(:,10)), 'Check alarm settings.');
fprintf('PI alarm tests passed. First low at %.1f s, first high at %.1f s.\n', ...
    t(find(lowTest(:,9),1)),t(find(highTest(:,10),1)));

if useSimulink
    mdl = build_tank(p,G(2,:));
    results.model = mdl;
    % Run each case without changing the PI settings saved in the SLX.
    targets = [repmat(p.target,1,4) 15 85];
    gains = G([1 2 3 4 2 2],:);
    gainNames = {'Kp','Ki','Kd','Kaw'};
    for j = 1:6
        in = Simulink.SimulationInput(mdl);
        in = in.setBlockParameter([mdl '/Setpoint'],'After',num2str(targets(j),16));
        for m = 1:4
            in = in.setBlockParameter([mdl '/Controller/' gainNames{m}], ...
                'Gain',num2str(gains(j,m),16));
        end
        out = sim(in);
        z = out.get('tankLog');
        if j<=4
            expected = data(:,:,j);
        elseif j==5
            expected = lowTest;
        else
            expected = highTest;
        end
        assert(isequal(size(z),size(expected)),'Check log dimensions and sample time.');
        delta = max(abs(z(:)-expected(:)));
        assert(isfinite(delta) && delta<1e-6, ...
            'Case %d disagrees with MATLAB. Largest absolute difference = %g',j,delta);
        fprintf('Case %d/6 passed. Maximum difference %.3g\n',j,delta);
    end
    results.verified = true;
    fprintf('All six Simulink checks passed. Saved model = %s.slx\n',mdl);
    open_system(mdl);
else
    fprintf('MATLAB only. Simulink checks skipped.\n');
end
if playTank, animateTank(t,data(:,:,2),p); end
end

function m = score(t,x,p)
% Score actual water level, not the noisy transmitter reading.
h = x(:,2); e = abs(x(:,1)-h); step = p.target-p.h0;
A = t>=p.change & t<p.disturb;
B = t>=p.disturb & t<p.noise;
C = t>=p.noise;
t10 = firstTime(t,A & h>=p.h0+0.1*step);
t90 = firstTime(t,A & h>=p.h0+0.9*step);
overshoot = 100*max(0,max(h(A))-p.target)/step;
settle = bandTime(t(A),e(A),0.02*step);
dip = max(0,p.target-min(h(B)));
recovery = bandTime(t(B),e(B),0.5);
lastError = e(find(B,1,'last'));
iae = p.Ts*sum(e(1:end-1));
movement = sum(abs(diff(x(C,4))));
m = [t90-t10 overshoot settle dip recovery lastError iae movement];
end

function v = firstTime(t,mask)
v = NaN;
if any(mask), v = t(find(mask,1)); end
end

function seconds = bandTime(t,e,tolerance)
last = find(e>tolerance,1,'last');
if isempty(last)
    seconds = 0;
elseif last==length(t)
    seconds = NaN;
else
    seconds = t(last+1)-t(1);
end
end

function plotResults(t,x,p)
fig = figure('Name','Tank control | comparison','Color','w', ...
    'Position',[50 65 1050 680]);
colors = [0.69 0.34 0.09; 0 0.48 0.44; 0.34 0.30 0.74; 0.76 0.2 0.25];
styles = {'--','-','-.',':'};
for panel = 1:4
    subplot(2,2,panel); hold on; grid on; box on;
    col = 2; cases = [1 2 3];
    if panel==2, cases = [2 4]; end
    if panel==4, cases = [2 3]; col = 4; end
    for j = cases
        plot(t,x(:,col,j),styles{j},'Color',colors(j,:),'LineWidth',1.7);
    end
    if panel~=4, stairs(t,x(:,1,1),'k:','LineWidth',1.3); ylabel('Level (cm)'); end
    xlabel('Time (s)');
    switch panel
        case 1
            title('Setpoint tracking'); xlim([0 p.disturb]);
            legend('P','PI','PID','Target','Location','southeast');
        case 2
            title('Pump saturation and integral windup'); xlim([0 p.disturb]);
            legend('PI with AW','PI without AW','Target','Location','southeast');
        case 3
            title('Extra outlet demand'); xlim([p.disturb-5 p.noise]);
            legend('P','PI','PID','Target','Location','southeast');
        case 4
            title('Response to sensor ripple'); xlim([p.noise p.noise+10]);
            ylabel('Pump command (L/s)'); legend('PI','PID','Location','best');
    end
end
print(fig,'comparison.png','-dpng','-r150');
end

function animateTank(t,x,p)
% Replay the computed PI trajectory. Closing the window stops playback.
fig = figure('Name','PI | level replay','Color','w','Position',[85 75 900 480]);
subplot(1,3,1); hold on; axis([0 1 0 100]); box on;
set(gca,'XTick',[]); ylabel('Tank level (cm)');
water = rectangle('Position',[0 0 1 x(1,2)],'FaceColor',[.44 .82 .91],'EdgeColor','none');
plot([0 1],[p.low p.low],'r:'); plot([0 1],[p.high p.high],'r:');
ref = plot([0 1],[p.h0 p.h0],'k--','LineWidth',2);
label = title('PI control');
subplot(1,3,[2 3]); hold on; box on; grid on;
stairs(t,x(:,1),'k--'); trace = plot(t(1),x(1,2),'Color',[0 .45 .4],'LineWidth',2);
axis([0 p.stop 0 100]); xlabel('Time (s)'); ylabel('Level (cm)');
legend('Target','True level','Location','southeast');
info = title('Flow balance');
for k = 1:5:length(t)
    if ~isgraphics(fig), break; end
    state = 'Normal';
    if x(k,9), state = 'LOW'; elseif x(k,10), state = 'HIGH'; end
    set(water,'Position',[0 0 1 x(k,2)]);
    set(ref,'YData',[x(k,1) x(k,1)]);
    set(label,'String',sprintf('%.2f cm | %s',x(k,2),state));
    set(trace,'XData',t(1:k),'YData',x(1:k,2));
    set(info,'String',sprintf('%.1f s     In %.2f L/s     Out %.2f L/s',t(k),x(k,5),x(k,6)));
    drawnow; pause(0.01);
end
end
