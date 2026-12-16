function state = extract_3d_takeoff_case(result, caseSeed)
%EXTRACT_3D_TAKEOFF_CASE Capture a production CROUCH-to-BOOST transition.
%   This is the BOOST specialization of extract_3d_mode_case. The returned
%   state contains plant truth, joint/wheel states, actuator lag states
%   approximated from output torque, and the exact packed estimator/controller
%   vectors at the first BOOST controller output.

if nargin < 2 || isempty(caseSeed)
    caseSeed = result.seed;
end
state = extract_3d_mode_case(result, 3, caseSeed);
end
