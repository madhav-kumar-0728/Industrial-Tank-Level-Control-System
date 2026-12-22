function mdl = build_tank(p,g)
% BUILD_TANK  Called by tank_demo. Creates a standalone editable PI model.
% Every parameter is written numerically. No base workspace setup is needed.
load_system('simulink');
mdl = 'TankLevelControl'; count = 1;
while bdIsLoaded(mdl) || ~isempty(which([mdl '.slx'])) || ...
      ~isempty(which([mdl '.mdl'])) || exist([mdl '.slx'],'file') || exist([mdl '.mdl'],'file')
    count = count+1;
    mdl = sprintf('TankLevelControl_%d',count);
end
new_system(mdl,'Model');
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep',num(p.Ts),'StartTime','0','StopTime',num(p.stop), ...
    'ReturnWorkspaceOutputs','on','SaveOutput','off','SaveTime','off');

% Main loop. Measurement returns from the transmitter to the controller.
s = mdl;
stepBlock(s,'Setpoint',[35 83 75 117],p.change,p.h0,p.target,p.Ts);
sub(s,'Controller',[175 75 335 185],'[0.81,0.90,1]');
controller([s '/Controller'],p,g);
sub(s,'Pump',[420 75 530 135],'[1,0.92,0.72]');
pump([s '/Pump'],p);
sub(s,'Tank',[615 75 755 165],'[0.75,0.94,0.88]');
tank([s '/Tank'],p);
stepBlock(s,'Extra demand',[475 205 515 235],p.disturb,0,p.load,p.Ts);
sub(s,'Transmitter',[590 340 755 450],'[0.81,0.90,1]');
sensor([s '/Transmitter'],p);
blk(s,'Signal Routing/Mux','Level pair',[880 45 886 105],'Inputs','2');
blk(s,'Sinks/Scope','Level scope',[975 55 1020 95]);
blk(s,'Signal Routing/Mux','Flow pair',[880 150 886 210],'Inputs','2');
blk(s,'Sinks/Scope','Flow scope',[975 160 1020 200]);
blk(s,'Signal Routing/Mux','Alarm pair',[880 360 886 420],'Inputs','2');
blk(s,'Sinks/Scope','Alarm scope',[975 370 1020 410]);
blk(s,'Signal Routing/Mux','Log signals',[1090 235 1098 520],'Inputs','10');
blk(s,'Sinks/To Workspace','Record',[1145 360 1250 395], ...
    'VariableName','tankLog','SaveFormat','Array','MaxDataPoints','inf','Decimation','1');

link(s,'Setpoint/1','Controller/1');
link(s,'Controller/1','Pump/1');
link(s,'Pump/1','Tank/1');
link(s,'Extra demand/1','Tank/2');
link(s,'Tank/1','Transmitter/1');
link(s,'Transmitter/1','Controller/2');
link(s,'Setpoint/1','Level pair/1'); link(s,'Tank/1','Level pair/2');
link(s,'Level pair/1','Level scope/1');
link(s,'Pump/1','Flow pair/1'); link(s,'Tank/2','Flow pair/2');
link(s,'Flow pair/1','Flow scope/1');
link(s,'Transmitter/2','Alarm pair/1'); link(s,'Transmitter/3','Alarm pair/2');
link(s,'Alarm pair/1','Alarm scope/1');
ports = {'Setpoint/1','Tank/1','Transmitter/1','Controller/1','Pump/1', ...
    'Tank/2','Controller/2','Controller/3','Transmitter/2','Transmitter/3'};
for k = 1:length(ports)
    link(s,ports{k},['Log signals/' num2str(k)]);
end
link(s,'Log signals/1','Record/1');
save_system(mdl,fullfile(pwd,[mdl '.slx']));
end

function controller(s,p,g)
% u = clip(bias + Kp*error + I - Kd*filteredSlope)
% I(k+1) = I(k) + Ts*(Ki*error + Kaw*(u-raw))
inputPort(s,'Target',1,[25 63 55 77]);
inputPort(s,'Reading',2,[25 403 55 417]);
adder(s,'Error',[115 55 145 115],'+-');
gain(s,'Kp',[205 53 270 87],g(1));
gain(s,'Ki',[205 155 270 189],g(2));
constant(s,'Bias',[550 15 615 45],p.bias,p.Ts);
adder(s,'Request',[730 40 760 190],'+++-');
blk(s,'Discontinuities/Saturation','Flow limit',[825 72 890 113], ...
    'LowerLimit','0','UpperLimit',num(p.qmax));
outputPort(s,'Command',1,[1000 85 1030 99]);
outputPort(s,'Integral',2,[1000 193 1030 207]);
outputPort(s,'Raw',3,[1000 298 1030 312]);
adder(s,'Clipping',[825 255 855 315],'+-');
gain(s,'Kaw',[665 267 725 303],g(4));
set_param([s '/Kaw'],'Orientation','left');
adder(s,'Integral rate',[320 155 350 215],'++');
gain(s,'Step I',[395 166 455 204],p.Ts);
adder(s,'Update I',[500 155 530 215],'++');
delay(s,'I state',[580 166 635 204],0,p.Ts);
adder(s,'Filter error',[115 395 145 455],'+-');
gain(s,'Slope',[210 407 275 443],1/p.Tf);
gain(s,'Kd',[575 407 635 443],g(3));
gain(s,'Step F',[330 490 390 525],p.Ts);
adder(s,'Update F',[455 480 485 540],'++');
delay(s,'F state',[575 490 630 530],p.h0,p.Ts);
link(s,'Target/1','Error/1'); link(s,'Reading/1','Error/2');
link(s,'Error/1','Kp/1'); link(s,'Error/1','Ki/1');
link(s,'Bias/1','Request/1'); link(s,'Kp/1','Request/2');
link(s,'I state/1','Request/3'); link(s,'Kd/1','Request/4');
link(s,'Request/1','Flow limit/1'); link(s,'Flow limit/1','Command/1');
link(s,'Request/1','Raw/1'); link(s,'I state/1','Integral/1');
link(s,'Flow limit/1','Clipping/1'); link(s,'Request/1','Clipping/2');
link(s,'Clipping/1','Kaw/1'); link(s,'Kaw/1','Integral rate/2');
link(s,'Ki/1','Integral rate/1'); link(s,'Integral rate/1','Step I/1');
link(s,'Step I/1','Update I/1'); link(s,'I state/1','Update I/2');
link(s,'Update I/1','I state/1');
link(s,'Reading/1','Filter error/1'); link(s,'F state/1','Filter error/2');
link(s,'Filter error/1','Slope/1'); link(s,'Slope/1','Kd/1');
link(s,'Slope/1','Step F/1'); link(s,'Step F/1','Update F/1');
link(s,'F state/1','Update F/2'); link(s,'Update F/1','F state/1');
end

function pump(s,p)
% A first-order pump cannot change its actual flow instantaneously.
inputPort(s,'Command',1,[20 83 50 97]);
adder(s,'Difference',[125 75 155 135],'+-');
gain(s,'Ts over tau',[225 85 300 125],p.Ts/p.pumpTau);
adder(s,'Next flow',[375 75 405 135],'++');
delay(s,'Flow state',[475 85 535 125],p.bias,p.Ts);
outputPort(s,'Inlet',1,[620 98 650 112]);
link(s,'Command/1','Difference/1'); link(s,'Flow state/1','Difference/2');
link(s,'Difference/1','Ts over tau/1'); link(s,'Ts over tau/1','Next flow/1');
link(s,'Flow state/1','Next flow/2'); link(s,'Next flow/1','Flow state/1');
link(s,'Flow state/1','Inlet/1');
end

function tank(s,p)
% h(k+1) = h(k) + Ts*(inlet - outlet)/litresPerCm.
inputPort(s,'Inlet',1,[25 68 55 82]);
inputPort(s,'Demand',2,[25 285 55 299]);
adder(s,'Net flow',[120 60 150 120],'+-');
gain(s,'Ts over capacity',[220 70 300 110],p.Ts/p.litresPerCm);
adder(s,'Next level',[365 60 395 120],'++');
delay(s,'Level state',[465 70 525 110],p.h0,p.Ts);
outputPort(s,'Level',1,[750 83 780 97]);
blk(s,'Discontinuities/Saturation','Nonnegative',[140 205 200 245], ...
    'LowerLimit','0','UpperLimit','inf');
blk(s,'Math Operations/Sqrt','Square root',[265 205 315 245],'Operator','sqrt');
gain(s,'Drain coefficient',[390 205 460 245],p.c);
adder(s,'Total outlet',[585 210 615 270],'++');
outputPort(s,'Outlet',2,[750 233 780 247]);
link(s,'Inlet/1','Net flow/1'); link(s,'Total outlet/1','Net flow/2');
link(s,'Net flow/1','Ts over capacity/1'); link(s,'Ts over capacity/1','Next level/1');
link(s,'Level state/1','Next level/2'); link(s,'Next level/1','Level state/1');
link(s,'Level state/1','Level/1'); link(s,'Level state/1','Nonnegative/1');
link(s,'Nonnegative/1','Square root/1'); link(s,'Square root/1','Drain coefficient/1');
link(s,'Drain coefficient/1','Total outlet/1'); link(s,'Demand/1','Total outlet/2');
link(s,'Total outlet/1','Outlet/1');
end

function sensor(s,p)
% A reproducible two-frequency measurement error and two indicator alarms.
inputPort(s,'True level',1,[20 48 50 62]);
blk(s,'Sources/Sine Wave','Ripple A',[30 115 75 155], ...
    'Amplitude','0.2','Frequency',num(2*pi*0.5),'SampleTime',num(p.Ts));
blk(s,'Sources/Sine Wave','Ripple B',[30 200 75 240], ...
    'Amplitude','0.1','Frequency',num(2*pi*1.3),'SampleTime',num(p.Ts));
adder(s,'Ripple',[165 140 195 200],'++');
stepBlock(s,'Enable noise',[155 270 195 310],p.noise,0,1,p.Ts);
blk(s,'Math Operations/Product','Gate',[265 165 305 215],'Inputs','**');
adder(s,'Measured',[355 40 385 100],'++');
outputPort(s,'Reading',1,[805 63 835 77]);
link(s,'Ripple A/1','Ripple/1'); link(s,'Ripple B/1','Ripple/2');
link(s,'Ripple/1','Gate/1'); link(s,'Enable noise/1','Gate/2');
link(s,'Gate/1','Measured/2'); link(s,'True level/1','Measured/1');
link(s,'Measured/1','Reading/1');
limits = [p.low p.high]; ops = {'<=','>='}; tags = {'Low','High'};
for k = 1:2
    y = 150+125*(k-1); tag = tags{k};
    constant(s,[tag ' limit'],[460 y+30 510 y+60],limits(k),p.Ts);
    blk(s,'Logic and Bit Operations/Relational Operator',[tag ' test'], ...
        [575 y 620 y+60],'Operator',ops{k});
    blk(s,'Signal Attributes/Data Type Conversion',[tag ' flag'], ...
        [680 y+10 745 y+50],'OutDataTypeStr','double');
    outputPort(s,[tag ' alarm'],k+1,[805 y+23 835 y+37]);
    link(s,'Measured/1',[tag ' test/1']);
    link(s,[tag ' limit/1'],[tag ' test/2']);
    link(s,[tag ' test/1'],[tag ' flag/1']);
    link(s,[tag ' flag/1'],[tag ' alarm/1']);
end
end

% The remaining helpers only draw blocks and wires.
function blk(s,kind,name,rect,varargin)
add_block(['simulink/' kind],[s '/' name],'Position',rect,varargin{:});
end
function sub(s,name,rect,color)
add_block('built-in/SubSystem',[s '/' name],'Position',rect,'BackgroundColor',color);
end
function inputPort(s,name,k,rect)
blk(s,'Ports & Subsystems/In1',name,rect,'Port',num(k));
end
function outputPort(s,name,k,rect)
blk(s,'Ports & Subsystems/Out1',name,rect,'Port',num(k));
end
function adder(s,name,rect,signs)
blk(s,'Math Operations/Sum',name,rect,'Inputs',signs,'IconShape','rectangular');
end
function gain(s,name,rect,value)
blk(s,'Math Operations/Gain',name,rect,'Gain',num(value));
end
function delay(s,name,rect,value,ts)
blk(s,'Discrete/Unit Delay',name,rect,'InitialCondition',num(value),'SampleTime',num(ts));
end
function constant(s,name,rect,value,ts)
blk(s,'Sources/Constant',name,rect,'Value',num(value),'SampleTime',num(ts));
end
function stepBlock(s,name,rect,t,a,b,ts)
blk(s,'Sources/Step',name,rect,'Time',num(t),'Before',num(a),'After',num(b),'SampleTime',num(ts));
end
function link(s,src,dst)
add_line(s,src,dst,'autorouting','on');
end
function str = num(x)
str = sprintf('%.16g',x);
end
