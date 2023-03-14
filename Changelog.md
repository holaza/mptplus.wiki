##  MPTplus R20230125

### Improvements/changes:
* Introduced the Rigid Tube MPC design.

###  Fixed bugs:
* _Non-Applicable_

### Bugs and known limitations:
* Do not use `toExplicit()` function to transform an implicit Tube MPC controller into the corresponding explicit controller. Use: `option = {'eMPC',1}; [iMPC,eMPC] = TMPCController(model,N,option)` instead.
* Prevent using the function `evaluate()` on the implicit Tube MPC controller as it leads to incorrect output in the current version of MPTplus, yet. Use `optimizer` instead.
* The current version of MPTplus always displays for explicit Tube MPC controller confusing information on the prediction horizon _N_=1, although the controller is constructed correctly for any value of _N_.
* The PWQ cost function is always computed (and plotted) subject to the original decision variables of the optimization problem (i.e., the expanded control inputs: _u_opt_, _x_opt_) regardless of the setting of the parameter `solType`. 