clear all
close all;


%################################################
simulation_type = 'windup';
%simulation_type = 'anti_windup'
%################################################
umin = -10;
umax = 10;

Ki = 1;
Kp = 0.5;
b0 =2;
a1 = 1;
a0 = 5;

%reference signal
ref_amp = 6;
ref_period = 40;
ref_dutyCycle = 50;

stop_time = 2*ref_period;

if strcmp(simulation_type,'windup')
    
    outdata = sim('with_windup', 'StopTime', num2str(stop_time));
    t = outdata.y.time;
    y = outdata.y.signals.values;
    ref = outdata.r;
    u = outdata.u.signals.values;
    u_before = outdata.u_before.signals.values;
    
    %first figure;
    figure(1);
    hold off;
    ph1(1) = plot(t,ref,'k--');
    hold on;
    ph1(2) = plot(t,y,'b');
    grid on;
    ylim([0 11]);
    set(ph1,'linewidth',2);
    set(gca,'fontsize',18);
    xlabel('time (sec)');
    ylabel('Output and reference');
    legend('Reference','Output');
    title('PI controller response with windup');

    %second figure
    figure(2);
    hold off;
    ph1(1) = plot(t,u_before,'k--');
    hold on;
    ph1(2) = plot(t,u,'b');
    grid on;
    set(ph1,'linewidth',2);
    set(gca,'fontsize',18);
    xlabel('time (sec)');
    ylabel('control signal');
    legend('Integral of error','u');
    title('Integrator windup in PI controller')

else

    % run PI controller without anti-windup
    outdata = sim('with_windup', 'StopTime', num2str(stop_time));

    % save original PI results
    tout_PI = outdata.y.time;
    ref_PI = outdata.r;
    y_PI = outdata.y.signals.values;
    eint_PI = outdata.simout1.signals.values;
    u_actual_PI = outdata.u.signals.values;

    % Run PI controller with anti-windup
    outdata = sim('anti_windup', 'StopTime', num2str(stop_time));

    % Extract anti-windup results
    tout_AW = outdata.y.time;
    ref_AW = outdata.r;
    y_AW = outdata.y.signals.values;

    eint_AW = outdata.simout1.signals.values;
    u_actual_AW = outdata.u.signals.values;

    % Reference and outputs
    figure(1);
    clf;

    ph1(1) = plot(tout_PI, ref_PI, 'k--');
    hold on;
    ph1(2) = plot(tout_PI, y_PI, 'b');
    ph1(3) = plot(tout_AW, y_AW, 'r');

    grid on;
    ylim([-3 11]);
    set(ph1, 'linewidth', 2);
    set(gca, 'fontsize', 18);

    xlabel('Time (sec)');
    ylabel('Output and reference');

    legend('Reference', ...
           'Output with windup', ...
           'Output with anti-windup');

    title('PI controller response: with and without anti-windup');

    % Integrator state and control signal
    figure(2);
    clf;
    ph = plot(tout_AW, eint_AW, 'r--', ...
          tout_AW, u_actual_AW, 'b');
    grid on;
    ylim([-11 11]);
    set(ph, 'linewidth', 2);
    set(gca, 'fontsize', 18);

    xlabel('Time (sec)');
    ylabel('Integral state and control signal');

    legend('Integral state', 'u');
    title('Integrator anti-windup');

end