# MPT+ wiki: Constraints-Removal-based MPC design

MPTplus enables **constraints-removal-based MPC (CR-MPC)** design, which aims to reduce the number of active constraints in the online optimization problem while preserving the behavior of the original MPC controller. This approach can significantly improve computational efficiency, especially for problems with many constraints.

The CR-MPC controller is constructed on top of a standard MPC controller using the `CRController` class.

### Basic MPC controller construction

```matlab
%% Standard MPC design
model = LTISystem(ss([1 1; 0 1], [1; 0.5], [1 0], 0,'Ts', 0.1));
model.x.max = [5; 5];
model.x.min = [-5; -5];
model.u.max = 1;
model.u.min = -1;
model.x.penalty = QuadFunction(diag([1 1]));
model.u.penalty = QuadFunction(0.1);
model.x.with('terminalPenalty');
model.x.terminalPenalty = model.LQRPenalty();
model.x.with('terminalSet');
model.x.terminalSet = model.LQRSet();

N = 5;
ctrl = MPCController(model,N);
```

### Construction of CR-MPC controller

The CR-MPC controller is obtained from the nominal MPC controller using:

```matlab
option = {'initializeType',1,...
          'CRfixed',0,...          % Enable constraint removal
          'SolveType',0,...
          'SigmaShiftBias',0,...
          'SigmaShiftGain',1};

crmpc = CRController(ctrl,option);
```

For comparison, a controller with constraint removal disabled can be constructed as:

```matlab
option = {'initializeType',1,...
          'CRfixed',1,...          % Disable constraint removal
          'SolveType',0,...
          'SigmaShiftBias',0,...
          'SigmaShiftGain',1};

nocrmpc = CRController(ctrl,option);
```

### Closed-loop simulation and comparison

```matlab
x0 = [5; -3];
Nsim = 20;

ClosedLoopData  = ctrl.simulate(x0, Nsim);
ClosedLoopData2 = crmpc.simulate(x0, Nsim);
ClosedLoopData3 = nocrmpc.simulate(x0, Nsim);
```

The CR-MPC controller produces the same closed-loop trajectories as the original MPC while reducing the number of active constraints during optimization.

### Visualization of results

```matlab
figure
subplot(4,1,1)
hold on, box on, grid on
xlabel('Control steps k')
ylabel('System states x(t)')
stairs([0:Nsim],ClosedLoopData.X(1,:),'b','LineWidth',2)
stairs([0:Nsim],ClosedLoopData.X(2,:),'g','LineWidth',2)
stairs([0:Nsim],ClosedLoopData2.X','r--','LineWidth',2)
legend('x1','x2','CRx1','CRx2')

subplot(4,1,2)
hold on, box on, grid on
xlabel('Control steps k')
ylabel('System inputs u(t)')
stairs([0:Nsim-1],ClosedLoopData.U,'LineWidth',2)
stairs([0:Nsim-1],ClosedLoopData2.U,'r--','LineWidth',2)
legend('u','CRu')

subplot(4,1,3)
hold on, box on, grid on
xlabel('Control steps k')
ylabel('Objective value J(t)')
stairs([0:Nsim-1],ClosedLoopData.cost,'LineWidth',2)
stairs([0:Nsim-1],ClosedLoopData2.cost,'r--','LineWidth',2)

subplot(4,1,4)
hold on, box on, grid off
xlabel('Control steps k')
ylabel('No. inactive constraints')
stairs([0:Nsim-1],ClosedLoopData2.ncons,'r--','LineWidth',2)

```


<img width="3538" height="2716" alt="CR" src="https://github.com/user-attachments/assets/dd529217-a7d7-4549-9066-a615549913d8" />




### Sigma-based constraint removal mechanism

The CR-MPC method relies on the values of the parameter `sigma`, which determine when constraints can be safely removed.

```matlab
sigmas = crmpc.CRparams.sigma(~isinf(crmpc.CRparams.sigma));
```

These values can be visualized together with the cost evolution to understand the constraint removal process.

### Adjusting sigma values

The aggressiveness of constraint removal can be tuned using `SigmaShiftGain` and `SigmaShiftBias`:

```matlab
option = {'SigmaShiftGain',2,'SolveType',1};
crmpcShifted = CRController(ctrl,option);
```

Increasing `SigmaShiftGain` results in more aggressive constraint removal.

### Effect of sigma shifting

The aggressiveness of constraint removal can be adjusted using the parameters `SigmaShiftGain` and `SigmaShiftBias`. These parameters modify the sigma thresholds that determine when constraints become inactive.

Increasing `SigmaShiftGain` results in earlier and more aggressive constraint removal. This leads to a reduction in the number of active constraints during optimization, as illustrated in the figure.

The figure compares:
- the nominal MPC controller,
- the CR-MPC controller,
- and the CR-MPC controller with shifted sigma values.

<img width="1184" height="967" alt="CRshifted" src="https://github.com/user-attachments/assets/5a9e952a-b973-4f32-8f4d-33089f930f20" />



While the closed-loop cost remains similar, the shifted controller typically achieves a lower number of active constraints, improving computational efficiency.

### Notes

* CR-MPC preserves the closed-loop behavior of the nominal MPC controller.
* The number of inactive constraints during optimization is available in `ClosedLoopData.ncons`.
* Use `CRfixed = 0` to enable constraint removal and `CRfixed = 1` to disable it.
* The method is particularly beneficial for problems with many constraints where online computational complexity is critical.
