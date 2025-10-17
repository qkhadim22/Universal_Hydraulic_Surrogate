close all

% Add path
addpath('./physics_models/');
addpath('./cma_es/');
addpath('./surrogate_models/');


% Generate_training_data
Ts                 = 1.000e-3;                  % Time step
[tt, xt   ]        = LFT_dynamics(Ts);
tic


% Train surrogate model
w1_0 = [1; -0.9] * 1e3;
w0_0 = 1;
w2_0 = [10; -10]*10;
w3_0 = [1; -1]*4.5e3;

tau_0 = 1/(2*pi*35);
xstart = [w1_0; w0_0; w2_0; w3_0; tau_0];
insigmax = abs(xstart) / 3;

% cmaesfun = @(p)fitfun(p, Ft, Ts);
%% Step 01: Surrogate training.

% cmaes is the standord optimization process. Available in Python and
% MATLAB. cmaesfun.m defines the minimization of Lumped fluid model (Physics-based model) 
% and approximation. 'mujoco_hydraulics' demonstrates the dynamics surrogate-assisted dynamic
% model.


inopts = cmaes('defaults');

tic
[wmin, ...      % minimum search point of last iteration
          fmin, ...      % function value of xmin
          counteval, ... % number of function evaluations done
          stopflag, ...  % stop criterion reached
          out, ...       % struct with various histories and solutions
          bestever ...   % struct containing overall best solution (for convenience)
    ] = cmaes( ...
    'cmaesfun', ...    % name of objective/fitness function
    xstart, ...    % objective variables initial point, determines N
    insigmax, ...   % initial coordinate wise standard deviation(s)
    inopts, ...    % options struct, see defopts below
    struct('tt', tt, 'Ts', Ts, 'xt', xt) ...   % arguments passed to objective function 
    )

toc
%% Step 02: Evaluate surrogate training

[tspan, xmh]                = surrogate_dynamics(Ts, wmin);

%++++++++++++++++++++++++++++++++++++++++++
      %PLOTTING
%++++++++++++++++++++++++++++++++++++++++++

fontSize  = 10;
LineWidth = 1.5;


for i = 1:3  % iterate over rows (signals)

    if i <= 3
        figure()
        set(groot, 'defaultAxesTickLabelInterpreter','latex');
        set(groot, 'defaultLegendInterpreter','latex');
        set(gcf, 'PaperUnits', 'centimeters');
        set(gcf, 'PaperPosition', [0 0 10 8]);
        set(gcf,'renderer','painters')

        hold on
        switch i
            case 1
                plot(tspan, 1000*xt(i,:), 'b', 'LineWidth', LineWidth)
                hold on
                plot(tspan, 1000*xmh(i,:), 'r', 'LineWidth', LineWidth)
                ylabel('Position [mm]')
                legend('Lumped fluid theory', 'Surrogate estimation','FontName','Times New Roman','FontSize',fontSize)
                yMin  = 1000;
                yMax  = 1600;
            case 2                
                plot(tspan, xt(i,:), 'b', 'LineWidth', LineWidth)
                hold on
                plot(tspan, xmh(i,:), 'r', 'LineWidth', LineWidth)
                ylabel('Position [mm]')
                legend('Lumped fluid theory', 'Surrogate estimation','FontName','Times New Roman','FontSize',fontSize)
                yMin  = -0.1;
                yMax  = 0.1;
            case 3
                plot(tspan, xt(i,:), 'b', 'LineWidth', LineWidth)
                hold on
                plot(tspan, xmh(i,:), 'r', 'LineWidth', LineWidth)
                ylabel('Position [mm]')
                legend('Lumped fluid theory', 'Surrogate estimation','FontName','Times New Roman','FontSize',fontSize)
                yMin  = -12;
                yMax  = 12;
        end
        hold off

        set(gca, 'YLim', [yMin yMax])
        set(gca, 'YTick', linspace(yMin, yMax, 6))
        set(gca, 'XTick', linspace(0, tspan(end), 6))
        set(gca, 'LineWidth', LineWidth)

        xlabel('Time [s]')
        grid minor
    else
        figure()
        set(groot, 'defaultAxesTickLabelInterpreter','latex');
        set(groot, 'defaultLegendInterpreter','latex');
        set(gcf, 'PaperUnits', 'centimeters');
        set(gcf, 'PaperPosition', [0 0 10 8]);
        set(gcf,'renderer','painters')
        grid minor
    end
end
