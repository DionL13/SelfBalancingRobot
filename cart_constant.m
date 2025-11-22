function [t, yvals] = cart_constant(m,M,g,d,L,beta,K,y0,t_i,v0,t0)
%{
Function holds cart at constant velocity to hold pendulum in upright position.
Takes in inputs of system as well as desired constant velocity v0 and time
to remain at spead for t0.
%}

% Defining time-varying variables
u_0 = beta*v0;
x_ref = @(t) [y0(1) + v0*(t-t_i); v0; 0; 0]; % Starts position at previous location (no instantaneous position jumps)

tspan = t_i:0.01:t_i+t0;
[t, yvals] = ode45(@(t,y) cartpend(y,m,M,g,d,L,beta,u_0-K*(y-x_ref(t))),tspan,y0);
end