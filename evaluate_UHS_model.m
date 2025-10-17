close all
addpath('./physics_models/');
addpath('./cma_es/');
addpath('./surrogate_models/');


Ts = 1e-3;

%% Physics_based models
tic
[tspan,  x_LFT]        = physics_based_PATU(Ts);
toc


%% Universal hydraulic surrogate solutions in Patu Crane

% Xmin1-Lift UHS for lift cylinder (Prepared in training)
% Xmin2-Tilt UHS for tilt cylinder (Prepared in training)

xmin1 =1.0e+06 *[0.135123052103990;-0.119049400897007;0.000124116163116;
                 0.023608753897718;-0.016767874672903;-0.945557181185832;
                  -1.432065309940478;  0.000000029617062];

xmin2 =   1.0e+05 *[-1.281300234699044;1.290192829215810;0.006034248496161;-0.120122342682856;
                    0.110203543465675;-1.148591745468543;-0.123079571715029;0.000000343434682];



% Surrogate-based simulation
tic
[~,    xmh_PATU]            = surrogate_based_PATU(Ts, xmin1, xmin2);
toc



%++++++++++++++++++++++++++++++++++++++++++
      %PLOTTING
%++++++++++++++++++++++++++++++++++++++++++

fontSize  = 10;
LineWidth = 1.5;


 for i = 1:4  % iterate over rows (signals)
   
    if i <= 4
        figure()
        set(groot, 'defaultAxesTickLabelInterpreter','latex');
        set(groot, 'defaultLegendInterpreter','latex');
        set(gcf, 'PaperUnits', 'centimeters');
        set(gcf, 'PaperPosition', [0 0 10 8]);
        set(gcf,'renderer','painters')

        hold on
        switch i
            case 1
                plot(tspan, rad2deg(x_LFT(i,:)), 'r', 'LineWidth', LineWidth)
                hold on
                plot(tspan, rad2deg(xmh_PATU(i,:)), 'Color', [0.6 0.8 1], 'LineWidth', LineWidth)
                ylabel('Angle [deg]')
                legend('Lumped fluid theory', 'UHS','FontName','Times New Roman','FontSize',fontSize)
                yMin  = -40;
                yMax  = 40;

            case 2
                plot(tspan, rad2deg(x_LFT(i,:)), 'r', 'LineWidth', LineWidth)
                hold on
                plot(tspan, rad2deg(xmh_PATU(i,:)), 'Color', [0.6 0.8 1], 'LineWidth', LineWidth)
                yMin  = -90;
                yMax  = -40;
                ylabel('Angle [deg]')
                legend('Lumped fluid theory', 'UHS','FontName','Times New Roman','FontSize',fontSize)
            case 3
                plot(tspan, rad2deg(x_LFT(i,:)), 'r', 'LineWidth', LineWidth)
                hold on
                plot(tspan, rad2deg(xmh_PATU(i,:)), 'Color', [0.6 0.8 1], 'LineWidth', LineWidth)
                ylabel('Angular velocity [deg/sec]')
                yMin  = -25;
                yMax  = 25;
                legend('Lumped fluid theory', 'UHS','FontName','Times New Roman','FontSize',fontSize)

            case 4
                plot(tspan, rad2deg(x_LFT(i,:)), 'r', 'LineWidth', LineWidth)
                hold on
                plot(tspan, rad2deg(xmh_PATU(i,:)), 'Color', [0.6 0.8 1], 'LineWidth', LineWidth)
                ylabel('Angular velocity [deg/sec]')

                yMin  = -25;
                yMax  = 25;
                legend('Lumped fluid theory', 'UHS','FontName','Times New Roman','FontSize',fontSize)
      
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
