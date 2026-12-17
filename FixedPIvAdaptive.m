%% FixedPIvAdaptive.m - fixed PI vs adaptive PI on a flat road
%   Model:       m*dv/dt = u - b*v
%   Controller:  u = Kp*e + Ki*integral(e),  e = r - v
%   Gain rule:   Kp = 0.3*m,  Ki = 0.3*b
%   Adaptive:    RLS estimates m and b, gains updated every 10 samples
clear; clc;                                   % clear old variables and the command window

T = 0.1;                                      % sample time (s)
N = 1200;                                     % number of samples (120 s)
t = (0:N-1)'*T;                               % time vector (s)
b = 50;                                       % resistance (Ns/m)
r = 5;                                        % target speed (m/s)
a_lim = 1.5;                                  % acceleration limit from the spec (m/s^2)
trucks = [1000 8000];                         % truck masses tested (kg)
names  = {'Fixed 1000 kg', 'Fixed 8000 kg', 'Adaptive'};   % controller names for the legend

V   = zeros(N, 3, 2);                         % speed results: [sample, controller, truck]
ACC = zeros(N, 3, 2);                         % acceleration results: [sample, controller, truck]
pk  = zeros(3, 2);                            % peak acceleration: [controller, truck]

%% Main Loop
for i = 1:2                                   % loop over the two trucks
    m = trucks(i);                            % true mass of this truck
    a = exp(-b*T/m);                          % true truck model --> share of speed kept each sample

    for c = 1:3                               % loop over the three controllers
        if c == 2                             % Fixed 8000 kg controller
            Kp = 0.3*8000;                    % proportional gain tuned for 8000 kg
        else                                  % Fixed 1000 kg and adaptive controllers
            Kp = 0.3*1000;                    % proportional gain tuned for 1000 kg (empty truck)
        end
        Ki = 0.3*b;                           % integral gain (same for all)

        m_hat = 1000;                         % starting mass estimate (empty truck)
        b_hat = 50;                           % starting resistance estimate
        alpha0 = exp(-b_hat*T/m_hat);         % starting alpha from these estimates
        th = [alpha0; (1 - alpha0)/b_hat];    % RLS estimates [alpha; beta]
        P = 1000*eye(2);                      % starting uncertainty of the estimates
        lambda = 0.95;                        % forgetting factor

        v = zeros(N,1);                       % speed for every sample, starts at 0
        integ = 0;                            % integral of the error, starts at 0

        for k = 1:N-1                         % run through every sample
            e = r - v(k);                     % speed error
            integ = integ + e*T;              % add this sample's error to the integral
            u = Kp*e + Ki*integ;              % PI controller: driving force (N)
            v(k+1) = a*v(k) + (1 - a)/b*u;    % truck: speed at the next sample

            if c == 3                         % estimator only runs for the adaptive controller
                phi = [v(k); u];              % known signals: current speed and force
                K  = P*phi / (lambda + phi'*P*phi);   % estimator gain
                th = th + K*(v(k+1) - phi'*th);       % correct estimates using prediction error
                P  = (P - K*phi'*P)/lambda;           % update the uncertainty
                if trace(P) > 2000                    % if the uncertainty grows too large
                    P = P*2000/trace(P);              % scale it back down
                end

                if th(2) > 0 && th(1) > 0 && th(1) < 1   % only use sensible estimates
                    b_new = (1 - th(1))/th(2);           % resistance from alpha and beta
                    m_new = -b_new*T/log(th(1));         % mass from alpha and resistance
                    b_hat = min(max(b_new, 10), 200);    % limit resistance to 10-200 Ns/m
                    m_hat = min(max(m_new, 500), 20000); % limit mass to 500-20000 kg
                end

                if mod(k, 10) == 0            % every 10 samples
                    Kp = 0.3*m_hat;           % new proportional gain from mass estimate
                    Ki = 0.3*b_hat;           % new integral gain from resistance estimate
                end
            end
        end
%% Measurements of the System
        accel  = [0; diff(v)]/T;              % acceleration at every sample (m/s^2)
        idx    = find(abs(v - r) > 0.02*r, 1, 'last') + 1;   % sample where the speed settles
        settle = t(idx);                      % last time outside the 2 % band
        OS  = max(0, (max(v) - r)/r*100);     % overshoot (%)
        acc = max(abs(accel));                % peak acceleration (m/s^2)
        fprintf('%d kg truck, %-14s settle %5.1f s   overshoot %5.2f %%   peak accel %5.2f m/s^2\n', m, names{c}, settle, OS, acc);    % print the results

        V(:, c, i)   = v;                     % save speed for the graphs
        ACC(:, c, i) = accel;                 % save acceleration for the graphs
        pk(c, i)     = acc;                   % save peak acceleration for the legend
    end
end

%% Graphs
figure('Position', [100 100 1100 700]);       % wide figure for two columns of plots
styles = {'-', '-', '--'};                    % fixed controllers solid, adaptive dashed

for i = 1:2                                   % loop over the two trucks
    subplot(2,2,2*i-1); hold on; grid on;     % left column: speed
    for c = 1:3                               % loop over the three controllers (adaptive drawn last, on top)
        plot(t, V(:, c, i), styles{c}, 'DisplayName', names{c});   % plot this controller's speed
    end
    plot([0 t(end)], [r r], 'k--', 'DisplayName', 'Setpoint');     % Setpoint Line
    ylabel('v (m/s)');                        % y-axis label
    ylim([0 7]);                              % y-axis range
    legend('Location', 'southeast');          % legend in the bottom right
    title(sprintf('%d kg truck: speed', trucks(i)));   % plot title
    subplot(2,2,2*i); hold on; grid on;       % right column: acceleration
    for c = 1:3                               % loop over the three controllers (adaptive drawn last, on top)
        plot(t, ACC(:, c, i), styles{c}, 'DisplayName', sprintf('%s (peak %.2f m/s^2)', names{c}, pk(c, i)));   % plot this controller's acceleration
    end
    plot([0 t(end)], [a_lim a_lim], 'r--', 'DisplayName', 'Limit (1.5 m/s^2)');  % acceleration limit line
    ylabel('a (m/s^2)');                      % y-axis label
    xlim([0 30]);                             % zoom in on the first 30 s, where the peaks are
    ylim([-1 13]);                            % y-axis range
    legend('Location', 'northeast');          % legend in the top right
    title(sprintf('%d kg truck: acceleration', trucks(i)));   % plot title
end
subplot(2,2,3); xlabel('t (s)');              % x-axis label on the bottom left plot
subplot(2,2,4); xlabel('t (s)');              % x-axis label on the bottom right plot
