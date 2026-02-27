clear; clc; close all;

port = "COM3"; 
baud = 115200; 
s = serialport(port, baud); 
configureTerminator(s, "LF"); 
flush(s);

% Parametri simulazione
dt = 0.001;
T  = 30;

r_drone = 0.5;

x_w   = 2.0;
y_min = -3;
y_max =  3;

N_wall = 30;   % densità
y_wall = linspace(y_min, y_max, N_wall);

p_obs_wall = [ ...
    x_w * ones(1,N_wall);
    y_wall
];

p_obs = p_obs_wall;
M = size(p_obs,2);

% Stato iniziale
x = [0; 0; 0; 0];

v_max = 1.0;
v_des = [0;0];
h_dot = 0;
% Figura
fig = figure('Name','Joystick Control with Obstacle');
figure(fig);

axis equal
axis([-5 5 -5 5])
grid on
hold on

% Punto
hPoint = plot(0,0,'ro','MarkerSize',10,'MarkerFaceColor','r');
theta = linspace(0,2*pi,100);
hDrone = plot( r_drone*cos(theta), r_drone*sin(theta), 'r','LineWidth',1.5);

plot([x_w x_w],[y_min y_max],'k','LineWidth',2);

% Linea distanza
hLine1 = plot([0 0],[0 0],'b--','LineWidth',1);
hLine2 = plot([0 0],[0 0],'b--','LineWidth',1);
hLine3 = plot([0 0],[0 0],'b--','LineWidth',1);
hText = text(-4,4,'','FontSize',12);

k = 1;
traj = []; 
hTraj = plot(NaN,NaN,'b','LineWidth',1.5);

%% LOOP
for t = 0:dt:T

    % INPUT
    if s.NumBytesAvailable > 0
        while s.NumBytesAvailable > 0
            line = readline(s);
        end
        vals = sscanf(line,'%d,%d');
        if numel(vals)==2
            joy_x = (vals(1)-512)/512;
            joy_y = (vals(2)-512)/512;
            v_des = v_max * [joy_x; -joy_y];
        end
    end

    % Stato
    p = x(1:2);
    v = x(3:4);

    % Controllo umano
    u_star = (v_des - v) / dt;

    % CBF 
    mu = 0.5; 
    % distanza da ogni ostacolo
    dist = zeros(M,1);
    for i = 1:M
        dist(i) = norm(p - p_obs(:,i)) - r_drone;
    end
    
    K = 3;   % numero di punti attivi

    [dist_sorted, idx] = sort(dist);
    idxK = idx(1:K); % punti attivi ordinati
    
    p_o_all = p_obs(:,idxK);

    delta  = (r_drone + 0.1).^2;
    delta1 = 3*(delta); 

    h_vals = zeros(K,1);
        
    u = u_star;
    
    % loop di iterazione per avere pruning basato su più ostacoli
    for j = 1:K
        dpj = p - p_o_all(:,j);
    
        if norm(dpj) < 1e-6
            continue
        end
    
        Pi = (dpj*dpj')/(dpj'*dpj);
        Pi_perp = eye(2) - Pi;
    
        h_j = dpj'*dpj + mu*dpj'*v - (r_drone+0.1)^2;
    
        if (h_j < delta1) && (dpj'*(mu*u + 2*v) < 0)
            u = -(2/mu)*Pi*v + Pi_perp*u;
        end
    end
    
    [h, j_star] = min(h_vals);
    
    dp = p - p_o_all(:,j_star);

    log.p(:,k)        = p;
    log.v(:,k)        = v;
    log.u_star(:,k)   = u_star;
    log.u(:,k)        = u;
    log.h(k)          = h;
    log.h_dot(k)      = h_dot;
    log.dist(k)       = norm(dp) - r_drone;
    log.t(k)          = t;

    % Dinamica
    p_dot = v;
    v_dot = u;
    x = x + dt*[p_dot; v_dot];

    % Monitorare
    dist_surface = norm(dp) - r_drone;
    h_dot = 2*dp'*v + mu*dp'*u;

    traj = [traj p]; 

    set(hLine1,'XData',[p(1) p_o_all(1,1)], 'YData',[p(2) p_o_all(2,1)]);
    set(hLine2,'XData',[p(1) p_o_all(1,2)], 'YData',[p(2) p_o_all(2,2)]);
    set(hLine3,'XData',[p(1) p_o_all(1,3)], 'YData',[p(2) p_o_all(2,3)]);
    set(hPoint,'XData',p(1),'YData',p(2));
    set(hText,'String', sprintf('Distance: %.2f | h = %.2f | hdot = %.2f', dist_surface, h, h_dot));
    set(hTraj, 'XData', traj(1,:),'YData', traj(2,:));
    set(hDrone, 'XData', p(1) + r_drone*cos(theta), 'YData', p(2) + r_drone*sin(theta));

    drawnow limitrate;
    pause(dt);
    
    k = k+1;

    if ~ishandle(fig), break, end
end

%% 
figure;
plot(log.t, log.h,'LineWidth',1.5); hold on
yline(0,'r--','h = 0');
xlabel('Time [s]');
ylabel('h');
title('CBF value');
grid on
%%
figure;
plot(log.t, log.h_dot,'LineWidth',1.5);
yline(0,'r--');
xlabel('Time [s]');
ylabel('h dot');
title('CBF derivative');
grid on
%%
figure;
subplot(2,1,1)
plot(log.t, vecnorm(log.u_star),'LineWidth',1.5); hold on
plot(log.t, vecnorm(log.u),'LineWidth',1.5);
legend('u^*','u');
ylabel('|u|');
grid on

subplot(2,1,2)
plot(log.t, vecnorm(log.u - log.u_star),'LineWidth',1.5);
ylabel('|u - u^*|');
xlabel('Time [s]');
title('CBF intervention magnitude');
grid on
%%
figure;
plot(log.t, log.dist,'LineWidth',1.5);
yline(0,'r--','Obstacle boundary');
xlabel('Time [s]');
ylabel('Distance to obstacle');
grid on

figure; hold on; axis equal; grid on
plot(log.p(1,:),log.p(2,:),'b','LineWidth',1.5)

% ostacolo
theta = linspace(0,2*pi,100);
for i = 1:M
    hObs(i) = plot(p_obs(1,i), p_obs(2,i),'k','LineWidth',2);
end

% vettori controllo
idx = 1:10:length(log.t);
quiver(log.p(1,idx),log.p(2,idx), ...
       log.u(1,idx),log.u(2,idx),0.3,'r');

title('Trajectory and CBF-modified control');
%%
for i=1:length(log.t)
    angle(i) = acos( dot(log.u(:,i),log.u_star(:,i)) / (norm(log.u(:,i))*norm(log.u_star(:,i))+1e-6) );
end

figure;
plot(log.t,angle*180/pi,'LineWidth',1.5)
ylabel('Angle [deg]');
xlabel('Time [s]');
title('Deviation induced by CBF');
grid on
%%
figure;
plot(log.t, vecnorm(log.u - log.u_star),'LineWidth',1.5);
xlabel('Time [s]');
ylabel('|u - u^*|');
title('CBF intervention magnitude');
grid on;