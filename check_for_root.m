%% Chceking root for positive theta_i

% Sample parameters similar to desired values
t0 = 5;
theta_err = 1/1000;
theta_i = pi/6;

f = @(c2) exp(c2*t0) / ((1/theta_err) * (c2^2*t0^2 + 2*c2*t0 + 2)) - theta_i/2;

fplot(f, [0, 3]) % plot to see if it crosses zero
ylim([-1 1])
hold on
plot([0 3], [0 0])

fzero(f, 1.5) % Searching for root by seeing when function crosses zero point. Close to 2.1 from plot

%% Checking root for negative theta_i

% NEED TO FIX: MAY NOT HAVE SOLUTION
% Sample parameters similar to desired vakues
t0 = 5;
theta_err = -1/1000; % Setting theta_err as negative to create an intersection. Since 
% only need theta close to 0, whether this is positive or negative won't
% have a large net effect. 
theta_i = -pi/10;

f = @(c2) exp(c2*t0) / ((1/theta_err) * (c2^2*t0^2 + 2*c2*t0 + 2)) - theta_i/2;

fplot(f, [1.8, 2]) % plot to see if it crosses zero
ylim([-0.1 0.1])
hold on
plot([0 3], [0 0])

fzero(f, 1.5) % Searching for root by seeing when function crosses zero point. Close to 1.9 from plot