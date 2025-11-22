function draw_cartpend(t,y, m,M,g,L,d,beta,u)
    % Function draws output values of cartpend() function in physical space
    % (x vs y). y corresponds t yvals of the output of ode45. 

    % Clearing plot to animate 
    clf 
    hold on % Draws plots on the same axis

    %% Defining Variables

    % Defining common quantities
    
    Sy = sin(y(3));
    Cy = cos(y(3));
    D = M + m*Sy^2;

    % Pendulum Visuals

        % Defining pendulum mass position

    pend_mass_x = y(1) + L*Sy;
    pend_mass_y = d + L*Cy;
    pend_mass_size = 7.5; % pendulum mass diameter

        % Defining pendulum arm position
   
    arm_pivot_x = y(1);
    arm_pivot_y = d;
    arm_end_x = pend_mass_x;
    arm_end_y = pend_mass_y;
    arm_width = 2;

    
    % Cart Visuals
    
        % Defining centre of cart position  

    cart_x = y(1);
    cart_y = d;
    
        % Dimensions of cart
    
    cart_right_edge = cart_x + 1;
    cart_left_edge = cart_x - 1;
    cart_top_edge = cart_y + 0.5;
    cart_bottom_edge = cart_y - 0.4;


    %% Drawing plot for a single timestep

        % Cart plot
    fill([cart_left_edge cart_right_edge cart_right_edge cart_left_edge], [cart_bottom_edge cart_bottom_edge cart_top_edge cart_top_edge], 'r') 

        % Defining axis limits
    x_max = 25;
    x_min = -x_max;
    y_max = 5;
    y_min = -y_max;

        % Pendulum mass plot
    plot([pend_mass_x], [pend_mass_y],'wo', 'MarkerFaceColor', 'w', 'MarkerSize', pend_mass_size)
    xlim([x_min x_max]);
    ylim([y_min y_max]);

        % Pendulum arm plot
    plot([arm_pivot_x arm_end_x], [arm_pivot_y arm_end_y], 'LineWidth', arm_width, 'Color', 'w')

        % Plotting ground below cart
    plot([x_min x_max], [0 0], 'Color', 'w')

    grid on
    pause(0.001)
    
end 

    
