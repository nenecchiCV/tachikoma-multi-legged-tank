function command = tachikomaSupervisoryCommand(modeRequest, options)
%TACHIKOMASUPERVISORYCOMMAND Create a TachikomaSupervisoryCommandBus-shaped struct.

arguments
    modeRequest = 0
    options.bodyVelocityCommand (3, 1) double = zeros(3, 1)
    options.poseCommand (3, 1) double = zeros(3, 1)
    options.jumpRequest (1, 1) logical = false
    options.estop (1, 1) logical = false
    options.recoveryRequest (1, 1) logical = false
end

command = struct();
command.bodyVelocityCommand = options.bodyVelocityCommand;
command.poseCommand = options.poseCommand;
command.modeRequest = modeRequest;
command.jumpRequest = options.jumpRequest;
command.estop = options.estop;
command.recoveryRequest = options.recoveryRequest;
end
