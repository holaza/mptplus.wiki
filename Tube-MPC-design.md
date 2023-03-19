MPTplus enables the rigid Tube MPC design according to: [Mayne et al., Automatica (2005): Robust model predictive control of constrained linear systems with bounded disturbances](https://www.sciencedirect.com/science/article/pii/S0005109804002870)

### Construction and evaluation of Tube MPC controller
Example on how to construct and evaluate Tube MPC controller:
###  Demo:
    %% TUBE MPC DESIGN
    % LTI system
    model = ULTISystem('A', [1, 1; 0, 1], 'B', [0.5; 1], 'E', [1, 0; 0, 1]);
    model.u.min = [-1];
    model.u.max = [ 1];
    model.x.min = [-200; -2]; 
    model.x.max = [ 200;  2];
    model.d.min = [-0.1; -0.1]; 
    model.d.max = [ 0.1;  0.1];
    % Penalty functions
    model.x.penalty = QuadFunction(diag([1, 1]));
    model.u.penalty = QuadFunction(diag([0.01]));
    % Prediction horizon
    N = 9;
    % Include the LQR-based terminal penalty and set for compact control law
    option = {'LQRstability',1, 'solType',1};
    % Construct Tube MPC controller
    TMPC = TMPCController(model,N,option)
    % TMPC evaluation
    x0 = [ -5; -2 ]; % Initial condition
    u = TMPC.evaluate(x0) % Implicit MPC evaluation
    [ u, feasible ] = TMPC.evaluate(x0) % Feasibility check

### How to evaluate the closed-loop simulation 
For the given Tube MPC controller, the closed-loop simulation can be evaluated by:

    % Closed-loop simulation
    % Note, function ".simulate" works only for solType == 1
    Nsim = 12; % Number of simulation steps
    control_loop = ClosedLoop(TMPC, model)
    ClosedLoopData = TMPC.simulate(x0, Nsim) % Tube MPC 
    figure(1),hold on, box on, grid on, xlabel('k'), xlabel('States x(k)')
    stairs([0,Nsim],[0;0],'k--')
    stairs([0:Nsim],ClosedLoopData.X(1,:))
    stairs([0:Nsim],ClosedLoopData.X(2,:))
    figure(2),hold on, box on, grid on, xlabel('k'), xlabel('States u(k)')
    stairs([0:Nsim-1],ClosedLoopData.U(1,:))

**Note:** function `.simulate` works only for the compact control law called for `solType = 1`.

### How to get the tube and the associated sets
For the given uncertain LTI `model` and prediction horizon `N`, get (approximated) minimum robust positive invariant set (the tube), sets of the conservative state and input constraints, and plot them (if applicable):

    % TMPC controller construction
    TMPC = TMPCController(model,N);
    % Tube 
    Tube = TMPC.TMPCparams.Tube
    figure, Tube.plot()
    % State constraints
    Xconservative = TMPC.TMPCparams.Xset
    figure, Xconservative.plot()
    % Input constraints
    Uconservative = TMPC.TMPCparams.Uset
    figure, Uconservative.plot()

### How to get the internal feedback controller and the associated terminal penalty and terminal set
For the given uncertain LTI `model` and prediction horizon `N`, get the internal feedback (discrete-time LQ-optimal) controller, corresponding terminal penalty (Lyapunov) matrix, and the associated terminal set, and plot them (if applicable):

    % TMPC controller construction
    TMPC = TMPCController(model,N)
    % K: u(0) = u_opt + K*( x(0) - x_opt )
    K = TMPC.TMPCparams.K
    % Terminal penalty: P > 0
    P = model.x.terminalPenalty.weight
    % Terminal set: X_N
    X_N = model.x.terminalSet
    figure, X_N.plot()

### How to return the particular variables of the feedback control law
For given feedback control law: _u(0) = u_opt + K*( x(0) - x_opt )_ , switch between returning the compact control input _u(0)_ and the vector of the particular variables _u_opt_ and _x_opt_ using the option `solType` - `{0/1}`. 
For the given uncertain LTI `model` and prediction horizon `N`, evaluate the vector of the particular variables _u_opt_ and _x_opt_:

    % Setup for exact control input 
    option = {'solType',0}
    % TMPC controller construction
    TMPC = TMPCController(model,N,option)
    % TMPC evaluation of exact control input
    x0 = [-5; -2]; % Initial condition
    [ ux, feasible, control_openloop ] = TMPC.evaluate(x0) % Enriched output

Evaluation of the compact control input _u(0)_:

    % Setup for compact control input 
    option = {'solType',1}
    % TMPC controller construction
    TMPC = TMPCController(model,N,option)
    % TMPC evaluation of compact control input
    x0 = [-5; -2]; % Initial condition
    [ u, feasible ] = TMPC.evaluate(x0) % Implicit MPC evaluation

### How to change the advanced settings of the tube construction
For the given uncertain LTI `model` and prediction horizon `N`, adopt the advanced settings of the tube construction using the parameters: 
`Tube_tol` - allowed tolerance for the convergence (default = `1e-4`),
`Tube_MaxIter` - maximal number of iterations (default = `1e3`) by running:

    % Setup for advanced configuration of the Tube construction
    option = {'Tube_tol',1e-3, 'Tube_MaxIter', 100}
    % TMPC controller construction
    [iMPC,eMPC,sol] = TMPCController(model,N,option)    
    Tube = sol.Tube
    figure, Tube.plot()