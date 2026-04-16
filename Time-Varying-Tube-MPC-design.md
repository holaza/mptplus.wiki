# MPT+ wiki update drafts

## 1) Time-Varying Tube MPC design

MPTplus enables, in addition to the default rigid Tube MPC design, also the **time-varying Tube MPC design**. In this formulation, the tube cross-sections evolve along the prediction horizon, which can reduce conservatism compared to rigid tubes while preserving robust constraint satisfaction. The design is enabled via the option `{'TubeType','timevarying'}`.

Note: The time-varying Tube MPC workflow shown below uses the same uncertain LTI model interface as the standard Tube MPC design and supports both compact and expanded solution formats through the parameter `solType`.

### Construction and evaluation of time-varying Tube MPC controller

Example on how to construct and evaluate a time-varying Tube MPC controller:

### Demo:

```matlab
%% TIME-VARYING TUBE MPC DESIGN
% LTI system
model = ULTISystem('A', [1, 1; 0, 1], 'B', [0.5; 1], 'E', [1, 0; 0, 1]);
% Input constraints
model.u.min = [-1];
model.u.max = [ 1];
% State constraints
model.x.min = [-100; -100];
model.x.max = [ 100;  100];
% Disturbance constraints
model.d.min = [-0.1; -0.1];
model.d.max = [ 0.1;  0.1];
% Penalty functions
model.x.penalty = QuadFunction(diag([1, 1]));
model.u.penalty = QuadFunction(diag([0.01]));
% Prediction horizon
N = 10;
% Options: time-varying tube + terminal penalty and constraints
option = {'TubeType','timevarying','LQRstability',1};
% Construct time-varying Tube MPC controller
TMPC = TMPCController(model,N,option);

% Controller evaluation via closed-loop simulation
x0 = [-5; -2]; % Initial condition
Nsim = 31;     % Number of simulation steps
data = TMPC.simulate(x0,Nsim);
```

### How to plot closed-loop state and input trajectories

For the given uncertain LTI `model` and prediction horizon `N`, the closed-loop simulation results of the time-varying Tube MPC controller can be plotted by:

```matlab
% Plot results
figure('Color','w','Position',[100 100 700 500])
subplot(2,1,1)
stairs(0:size(data.X,2)-1, data.X','LineWidth',1.5)
grid on; box on
set(gca,'FontSize',12)
xlim([0 size(data.X,2)-1])
ylabel('$x$','Interpreter','latex')
title('State trajectories','Interpreter','latex')
legend('$x_1$','$x_2$','Interpreter','latex','Location','best')
subplot(2,1,2)
stairs(0:size(data.U,2)-1, data.U','LineWidth',1.5)
grid on; box on
set(gca,'FontSize',12)
xlim([0 size(data.U,2)])
xlabel('Time step','Interpreter','latex')
ylabel('$u$','Interpreter','latex')
title('Input trajectory','Interpreter','latex')
```

### Returning the expanded control variables with `solType = 0`

The time-varying Tube MPC controller also supports the expanded solution format through `{'solType',0}`. In this case, the controller returns data that additionally expose the nominal trajectories.

```matlab
%% Regulation problem + solType = 0
% LTI system
model = ULTISystem('A', [1, 1; 0, 1], 'B', [0.5; 1], 'E', [1, 0; 0, 1]);
model.u.min = [-1];
model.u.max = [ 1];
model.x.min = [-100; -100];
model.x.max = [ 100;  100];
model.d.min = [-0.1; -0.1];
model.d.max = [ 0.1;  0.1];
model.x.penalty = QuadFunction(diag([1, 1]));
model.u.penalty = QuadFunction(diag([0.01]));
N = 10;
option = {'TubeType','timevarying','LQRstability',1,'solType',0};
TMPC = TMPCController(model,N,option);

x0 = [-5; -2];
Nsim = 31;
data = TMPC.simulate(x0,Nsim);
```

The resulting closed-loop state and input trajectories can be plotted as before:

```matlab
figure('Color','w','Position',[100 100 700 500])
subplot(2,1,1)
stairs(0:size(data.X,2)-1, data.X','LineWidth',1.5)
grid on; box on
set(gca,'FontSize',12)
xlim([0 size(data.X,2)-1])
ylabel('$x$','Interpreter','latex')
title('State trajectories','Interpreter','latex')
legend('$x_1$','$x_2$','Interpreter','latex','Location','best')
subplot(2,1,2)
stairs(0:size(data.U,2)-1, data.U','LineWidth',1.5)
grid on; box on
set(gca,'FontSize',12)
xlim([0 size(data.U,2)])
xlabel('Time step','Interpreter','latex')
ylabel('$u$','Interpreter','latex')
title('Input trajectory','Interpreter','latex')
```

The nominal state and nominal input trajectories are available in `data.Xnominal` and `data.Unominal`:

```matlab
figure('Color','w','Position',[100 100 700 500])
subplot(2,1,1)
stairs(0:size(data.Xnominal,2)-1, data.Xnominal','LineWidth',1.5)
grid on; box on
set(gca,'FontSize',12)
xlim([0 size(data.Xnominal,2)-1])
ylabel('$x$','Interpreter','latex')
title('Nominal state trajectories','Interpreter','latex')
legend('$x_1$','$x_2$','Interpreter','latex','Location','best')
subplot(2,1,2)
stairs(0:size(data.Unominal,2)-1, data.Unominal','LineWidth',1.5)
grid on; box on
set(gca,'FontSize',12)
xlim([0 size(data.Unominal,2)])
xlabel('Time step','Interpreter','latex')
ylabel('$u$','Interpreter','latex')
title('Nominal input trajectory','Interpreter','latex')
```

### How to recreate state-space trajectory figures

For selected initial conditions, MPTplus can directly visualize the state evolution and the feasible domain.

```matlab
%% Recreate figures from the paper
% LTI system
model = ULTISystem('A', [1, 1; 0, 1], 'B', [0.5; 1], 'E', [1, 0; 0, 1]);
model.u.min = [-1];
model.u.max = [ 1];
model.x.min = [-100; -100];
model.x.max = [ 100;  2];
model.d.min = [-0.1; -0.1];
model.d.max = [ 0.1;  0.1];
model.x.penalty = QuadFunction(diag([1, 1]));
model.u.penalty = QuadFunction(diag([0.01]));
N = 10;
option = {'TubeType','timevarying','LQRstability',1,'solType',0};
TMPC = TMPCController(model,N,option);

x0 = [48.5; -8.4];
Nsim = 30;
data = TMPC.simulate(x0,Nsim);

% Plot figures
TMPC.PlotStateTrajectory(data.X(:,5))
TMPC.PlotStateTrajectory(x0,Nsim)

% Plot state trajectory with the feasible domain
 eTMPC = TMPC.toExplicit();
 eTMPC.PlotStateTrajectory(x0,Nsim)
```

### Notes

* Use `{'TubeType','timevarying'}` to switch from the default rigid tube construction to the time-varying tube formulation.
* Use `{'solType',0}` when nominal closed-loop trajectories `Xnominal` and `Unominal` are required.
* The example above illustrates closed-loop simulation and plotting for 2D uncertain LTI systems.
* A 1D/3D extension is currently marked in the demo as TODO and is not yet documented here.

---

