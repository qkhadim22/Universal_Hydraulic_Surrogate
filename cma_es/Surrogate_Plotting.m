function Surrogate_Plotting(tspan,poptim,xt,xmh)

param                       = Get_parameters_Patu();
[~,joints,pos,param_bod]   = Get_bodies_PATU_model_semi();


A1     = param.S_A1;             % diameter of cylinder
A2     = param.S_A2;       % diameter of piston    % diameter of piston
l0     = 1.458017279750915;
m      = param.m;                       % Mass
k      = param.k;                        
b      = param.b;
g      = param.g;
x0     = param.x_0;
% A1     = param.C1_A1;             % diameter of cylinder
% A2     = param.C1_A2;       % diameter of piston    % diameter of piston
% l0     = 1.025512197071432;

Ft      = zeros(size(tspan));
Ftm     = zeros(size(tspan));

Fcm     = zeros(size(tspan));
Fcy     = zeros(size(tspan));
aS      = zeros(size(tspan));
aM      = zeros(size(tspan));

N = length(tspan);

for ii = 1 : N

    
 % Actuator position, velocity, angle, angular velocity and forces
 % in surrogate model.
    Fcy(ii)         = xt(3,ii)*A1-xt(4,ii)*A2;
    Fcm(ii)          = mujoco_force(xmh(:,ii), poptim, l0);
%     Ft(ii)          = (Fcy(ii)-b*xt(2,ii)-k*(xt(1,ii)-x0)-m*g);
%     Ftm(ii)         = Fcm(ii)-b*xmh(2,ii)-k*(xmh(1,ii)-x0)-m*g;

   Ft(ii)          = (Fcy(ii)-b*xt(2,ii)+k*(xt(1,ii)-x0)); %(Fs+b*dots-k*(s-x0))
    Ftm(ii)         = Fcm(ii)-b*xmh(2,ii)+k*(xmh(1,ii)-x0);

%    Ft(ii)          = (Fcy(ii)-b*xt(2,ii)-k*(xt(1,ii)-x0)); %(Fs+b*dots-k*(s-x0))
%     Ftm(ii)         = Fcm(ii)-b*xmh(2,ii)-k*(xmh(1,ii)-x0);

    aS(ii)          = Ft(ii)/m;
    aM(ii)          = Ftm(ii)/m;
 

end

perc_FA_RMSE=[100*rms(Fcy(1,:)-Fcm(1,:),2)./(max(Fcy(1,:),[],2)-min(Fcy(1,:),[],2))]
perc_FT_RMSE=[100*rms(Ft(1,:)-Ftm(1,:),2)./(max(Ft(1,:),[],2)-min(Ft(1,:),[],2))]
perc_x_RMSE=[rms(xt(1,:)-(xmh(1,:)),2)./(max(xt(1,:),[],2)-min(xt(1,:),[],2))]


perc_xp_RMSE=[100*rms(xt(2,:)-(xmh(2,:)),2)./(max(xt(2,:),[],2)-min(xt(2,:),[],2))]
perc_xpp_RMSE=[100*rms(aS(1,:)-(aM(1,:)),2)./(max(aS(1,:),[],2)-min(aS(1,:),[],2))]

% percentage_x_surrogate_RMSE=[100*rms(xt(1, :)-(sqrt(3)+xmh(1, :) ),2)./(max(xt(1, :),[],2)-min(xt(1, :),[],2))]
% 
% percentage_dx_surrogate_RMSE=[100*rms(xt(2, :)-(xmh(2, :) ),2)./(max(xt(2, :),[],2)-min(xt(2, :),[],2))]
% 
% 
% percentage_x_fourbar_RMSE=[100*rms(xt_fb(1, :)-(xmh_fourbar(1, :) ),2)./(max(xt_fb(1, :),[],2)-min(xt_fb(1, :),[],2))]
% 
% percentage_dx_fourbar_RMSE=[100*rms(xt_fb(2, :)-(xmh_fourbar(2, :) ),2)./(max(xt_fb(2, :),[],2)-min(xt_fb(2, :),[],2))]



%% Surrogate Model

% 
% % Angle and angular velocity
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[0.5,-40,1.5,80], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[2.5,-40,2,80], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[5,-40,2,80], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[7.5,-40,2,80], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, 1000*(xt(1, :)), 'b', tspan, 0+1000*(xmh(1, :)),'r', 'LineWidth', 1.5)
% set(gca, 'ylim', [800 1200])
% set(gca, 'ytick', 800:80:1200)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Actuator position [mm]')
% grid minor
% print -depsc2 Figures/LiftActuator_Position.eps
% 
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, (xt(2, :)), 'b', tspan, (xmh(2, :)),'r','LineWidth', 1.5)
% set(gca, 'ylim', [-0.15 0.20])
% set(gca, 'ytick', -0.15:0.07:0.20)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Actuator velocity [m/s]')
% grid minor
% print -depsc2 Figures/LiftActuator_Velocity.eps
% 
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% %rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, (Fcy), 'b', tspan, Fcm,'r','LineWidth', 1.5)
% set(gca, 'ylim', [1.e4 4e4])
% set(gca, 'ytick', 1.e4:3e4/5:4e4)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Actuator force [N]')
% grid minor
% print -depsc2 Figures/LiftActuator_Force.eps
% 
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% %rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, aS, 'b', tspan, aM,'r','LineWidth', 1.5)
% set(gca, 'ylim', [-10 10])
% set(gca, 'ytick', -10:4:10)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Acceleration [m/s2]')
% grid minor
% print -depsc2 Figures/LiftActuator_Acceleration.eps

% 
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, 1000*(xt(1, :)), 'b', tspan, 0+1000*(xmh(1, :)),'r', 'LineWidth', 1.5)
% set(gca, 'ylim', [1000 1800])
% set(gca, 'ytick', 1000:160:1800)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Actuator position [mm]')
% grid minor
% print -depsc2 Figures/TiltActuator_Position.eps
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, (xt(2, :)), 'b', tspan, (xmh(2, :)),'r','LineWidth', 1.5)
% set(gca, 'ylim', [-0.15 0.20])
% set(gca, 'ytick', -0.15:0.07:0.20)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Actuator velocity [m/s]')
% grid minor
% print -depsc2 Figures/TiltActuator_Velocity.eps
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% %rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, (Fcy), 'b', tspan, Fcm,'r','LineWidth', 1.5)
% set(gca, 'ylim', [-6000 1200])
% set(gca, 'ytick', -6000:1440:1200)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Actuator force [N]')
% grid minor
% print -depsc2 Figures/TiltActuator_Force.eps
% 
% 
% figure()
% set(groot, 'defaultAxesTickLabelInterpreter','latex');
% set(groot, 'defaultLegendInterpreter','latex');
% set(gcf, 'PaperUnits', 'centimeters');
% set(gcf, 'PaperPosition', [0 0 10 8]);
% set(gcf,'renderer','painters')
% % rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% % hold on;  grid minor;
% % set(gca, "Layer", "top")
% % rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% % rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% %rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% plot(tspan, aS, 'b', tspan, aM,'r','LineWidth', 1.5)
% set(gca, 'ylim', [-10 10])
% set(gca, 'ytick', -10:4:10)
% set(gca, 'xlim', [0 tspan(end)])
% set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
% set(gca, 'LineWidth', 1.5)
% legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
% xlabel('Time [s]')
% ylabel('Acceleration [m/s2]')
% grid minor
% print -depsc2 Figures/TiltActuator_Acceleration.eps





figure()
set(groot, 'defaultAxesTickLabelInterpreter','latex');
set(groot, 'defaultLegendInterpreter','latex');
set(gcf, 'PaperUnits', 'centimeters');
set(gcf, 'PaperPosition', [0 0 10 8]);
set(gcf,'renderer','painters')
% rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% hold on;  grid minor;
% set(gca, "Layer", "top")
% rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% hold on;  grid minor;
% set(gca, "Layer", "top")
% rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
plot(tspan, 1000*(xt(1, :)), 'b', tspan, 0+1000*(xmh(1, :)),'r', 'LineWidth', 1.5)
set(gca, 'ylim', [1200 2000])
set(gca, 'ytick', 1200:160:2000)
set(gca, 'xlim', [0 tspan(end)])
set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
set(gca, 'LineWidth', 1.5)
legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
xlabel('Time [s]')
ylabel('Actuator position [mm]')
grid minor
% print -depsc2 Figures/Actuator_Position.eps

figure()
set(groot, 'defaultAxesTickLabelInterpreter','latex');
set(groot, 'defaultLegendInterpreter','latex');
set(gcf, 'PaperUnits', 'centimeters');
set(gcf, 'PaperPosition', [0 0 10 8]);
set(gcf,'renderer','painters')
% rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% hold on;  grid minor;
% set(gca, "Layer", "top")
% rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% hold on;  grid minor;
% set(gca, "Layer", "top")
% rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
plot(tspan, (xt(2, :)), 'b', tspan, (xmh(2, :)),'r','LineWidth', 1.5)
set(gca, 'ylim', [-0.15 0.20])
set(gca, 'ytick', -0.15:0.07:0.20)
set(gca, 'xlim', [0 tspan(end)])
set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
set(gca, 'LineWidth', 1.5)
legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
xlabel('Time [s]')
ylabel('Actuator velocity [m/s]')
grid minor
% print -depsc2 Figures/Actuator_Velocity.eps

figure()
set(groot, 'defaultAxesTickLabelInterpreter','latex');
set(groot, 'defaultLegendInterpreter','latex');
set(gcf, 'PaperUnits', 'centimeters');
set(gcf, 'PaperPosition', [0 0 10 8]);
set(gcf,'renderer','painters')
% rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% hold on;  grid minor;
% set(gca, "Layer", "top")
% rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
%rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
plot(tspan, (Fcy), 'b', tspan, Fcm,'r','LineWidth', 1.5)
set(gca, 'ylim', [2000 7000])
set(gca, 'ytick', 2000:1000:7000)
set(gca, 'xlim', [0 tspan(end)])
set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
set(gca, 'LineWidth', 1.5)
legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
xlabel('Time [s]')
ylabel('Actuator force [N]')
grid minor
% print -depsc2 Figures/Actuator_Force.eps


figure()
set(groot, 'defaultAxesTickLabelInterpreter','latex');
set(groot, 'defaultLegendInterpreter','latex');
set(gcf, 'PaperUnits', 'centimeters');
set(gcf, 'PaperPosition', [0 0 10 8]);
set(gcf,'renderer','painters')
% rectangle(Position=[2,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
% hold on;  grid minor;
% set(gca, "Layer", "top")
% rectangle(Position=[6,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
% rectangle(Position=[12,1500,2,1800], FaceColor=[0.75 0.8 0.8], EdgeColor=[0.5 0.5 0.5])
%rectangle(Position=[18,1500,2,1800], FaceColor=[0.8 0.8 0.75], EdgeColor=[0.5 0.5 0.5])
plot(tspan, aS, 'b', tspan, aM,'r','LineWidth', 1.5)
set(gca, 'ylim', [-10 10])
set(gca, 'ytick', -10:4:10)
set(gca, 'xlim', [0 tspan(end)])
set(gca, 'xtick', 0:tspan(end)/5:tspan(end))
set(gca, 'LineWidth', 1.5)
legend('Lumped theory', 'Surrogate model','Fontname','Times New Roman','Fontsize',10)
xlabel('Time [s]')
ylabel('Acceleration [m/s2]')
grid minor
% print -depsc2 Figures/Actuator_Acceleration.eps

aS(1)-aM(1) %5.550877924059101e+02, 314.8831


end