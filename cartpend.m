function dy = cartpend(y, m, M, g, d, L, beta, u)
    %{
     Defines the time derivative of the state space vector, a 1x4 matrix given
     by dy = dy/dt = d/dt([x ; v ; theta; omega]). Outputs the time
     derivative after each time step. Full nonlinear system
    %}
    
    % Defining common quantities
    
    Sy = sin(y(3));
    Cy = cos(y(3));
    D = M + m*Sy^2;
    
    % Defining state space dynamics 
    
    dy(1,1) = y(2); % x dot
    dy(2,1) = (1/D)*(m*Sy*(L*y(4)^2 - g*Cy) + u - beta*y(2)); % v dot
    dy(3,1) = y(4); % theta dot
    dy(4,1) = (1/(L*D))*(-(m*L*y(4)^2*Cy - (M+m)*g)*Sy - u*Cy + beta*Cy*y(2)); % omega dot
end
