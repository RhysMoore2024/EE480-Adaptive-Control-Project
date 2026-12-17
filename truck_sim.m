% truck_sim.m - two fixed PI controllers on a flat road 1k vs 8k
%   Model:       m*dv/dt = u - b*v
%   Controller:  u = Kp*e + Ki*integral(e),  e = r - v
%   Gain rule:   Kp = 0.3*m,  Ki = 0.3*b
clear; clc;

T = 0.1;  N = 1200;  t = (0:N-1)'*T;     % 120 s
b = 50;                                   % resistance (Ns/m)
r = 5;                                    % target speed (m/s)

tuned  = [1000 8000];                     % mass each controller is tuned for
trucks = [1000 8000];                     % actual truck masses tested

for c = 1:2
    Kp = 0.3*tuned(c);  Ki = 0.3*b;
    subplot(2,1,c); hold on; grid on;

    for i = 1:2
        m = trucks(i);
        a = exp(-b*T/m);
        v = zeros(N,1);  integ = 0;
        for k = 1:N-1
            e = r - v(k);
            integ = integ + e*T;
            u = Kp*e + Ki*integ;
            v(k+1) = a*v(k) + (1 - a)/b*u;
        end
        plot(t, v, 'DisplayName', sprintf('%d kg truck', m));
        fprintf('Tuned for %d kg, %d kg truck: peak speed %.2f m/s, peak accel %.2f m/s^2\n', ...
            tuned(c), m, max(v), max(diff(v))/T);
    end

    plot([0 t(end)], [r r], 'k--', 'HandleVisibility', 'off');
    ylabel('v (m/s)');  ylim([0 7]);  legend('Location', 'southeast');
    title(sprintf('PI tuned for %d kg (Kp = %d, Ki = %d)', tuned(c), Kp, Ki));
end
xlabel('t (s)');
