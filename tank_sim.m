function x = tank_sim(p,g,target)
% TANK_SIM  Start here to understand the control loop.
% Units are cm, seconds and litres. One row of x is one sample.
% g = [Kp Ki Kd Kaw]. The fourth gain corrects integral windup.
Kp = g(1); Ki = g(2); Kd = g(3); Kaw = g(4);
t = (0:p.Ts:p.stop)';
x = zeros(length(t),10);
h = p.h0;                  % true water level
q = p.bias;                % flow that balances the initial drain
I = 0;                     % integral contribution in L/s
f = h;                     % filtered level for the optional D term

for k = 1:length(t)
    % 1. Create repeatable inputs. A step is 0 before its time and 1 after.
    r = p.h0 + (target-p.h0)*(t(k) >= p.change);
    draw = p.load*(t(k) >= p.disturb);
    ripple = 0.2*sin(2*pi*0.5*t(k)) + 0.1*sin(2*pi*1.3*t(k));
    y = h + (t(k) >= p.noise)*ripple;   % transmitter reading
    low = y <= p.low;
    high = y >= p.high;

    % 2. The pump receives the limited command, never the raw request.
    e = r - y;
    slope = (y-f)/p.Tf;                % filtered rate of measured level
    raw = p.bias + Kp*e + I - Kd*slope;
    u = min(p.qmax,max(0,raw));

    % 3. The drain is driven by gravity. The extra draw is independent.
    outlet = p.c*sqrt(max(h,0)) + draw;
    x(k,:) = [r h y u q outlet I raw low high];

    % 4. Advance every state by one sample using its present rate.
    % When raw > qmax, u-raw is negative and unwinds the integral.
    I = I + p.Ts*(Ki*e + Kaw*(u-raw));
    f = f + p.Ts*slope;
    h = h + p.Ts*(q-outlet)/p.litresPerCm;
    q = q + p.Ts*(u-q)/p.pumpTau;      % pump takes time to respond
end
assert(all(isfinite(x(:))) && all(x(:,2)>=0 & x(:,2)<=100), ...
    'Tank outside its modelled range. Reduce demand, target or gains.');
end
