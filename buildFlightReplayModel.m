function model = buildFlightReplayModel()
%BUILDFLIGHTREPLAYMODEL Create a runnable, unsaved closed loop with a gust.
% open_system(buildFlightReplayModel()) displays the generated diagram.
load_system('simulink')
[~,id] = fileparts(tempname);
model = ['flight_' id];
new_system(model);
try
    cases = flightReplayCases();
    workspace = get_param(model,'ModelWorkspace');
    assignin(workspace,'flight',cases(3));
    set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
        'FixedStep','flight.Step','StopTime','flight.Time(end)', ...
        'ReturnWorkspaceOutputs','on','SaveOutput','off','SaveTime','off');

    block('Sources/From Workspace','Mission',[20 175 130 225], ...
        'VariableName','[flight.Time flight.X flight.V flight.A flight.Wind]', ...
        'SampleTime','flight.Step','Interpolate','off','OutputAfterFinalValue','Holding final value');
    block('Signal Routing/Demux','Inputs',[175 75 180 395],'Outputs','[3 3 3 3]');
    wire('Mission/1','Inputs/1');
    block('Math Operations/Sum','Position error',[240 100 265 140],'Inputs','+-');
    block('Math Operations/Sum','Speed error',[240 180 265 220],'Inputs','+-');
    block('Math Operations/Gain','Position gain',[315 100 375 140],'Gain','2');
    block('Math Operations/Gain','Speed gain',[315 180 375 220],'Gain','1.4');
    wire('Inputs/1','Position error/1');
    wire('Inputs/2','Speed error/1');
    wire('Position error/1','Position gain/1');
    wire('Speed error/1','Speed gain/1');

    block('Math Operations/Sum','Demand',[430 150 460 250],'Inputs','+++');
    wire('Position gain/1','Demand/1');
    wire('Speed gain/1','Demand/2');
    wire('Inputs/3','Demand/3');
    limit = 'flight.Force/(flight.DryMass+flight.Payload)';
    block('Discontinuities/Saturation','Force limit',[510 180 570 220], ...
        'UpperLimit',limit,'LowerLimit',['-' limit]);
    block('Discrete/Discrete State-Space','Actuator',[620 175 735 225], ...
        'A','exp(-flight.Step/flight.Tau)*eye(3)', ...
        'B','(1-exp(-flight.Step/flight.Tau))*eye(3)', ...
        'C','eye(3)','D','zeros(3)','SampleTime','flight.Step');
    wire('Demand/1','Force limit/1');
    wire('Force limit/1','Actuator/1');

    block('Math Operations/Sum','Relative wind',[435 335 460 375],'Inputs','++');
    block('Math Operations/Gain','Drag',[515 335 575 375],'Gain','0.6');
    wire('Inputs/4','Relative wind/2');
    wire('Speed error/1','Relative wind/1');
    wire('Relative wind/1','Drag/1');
    block('Math Operations/Sum','Acceleration',[790 185 815 245],'Inputs','++');
    wire('Actuator/1','Acceleration/1');
    wire('Drag/1','Acceleration/2');
    block('Discrete/Discrete State-Space','Point mass',[865 190 985 240], ...
        'A','[eye(3) flight.Step*eye(3);zeros(3) eye(3)]', ...
        'B','[0.5*flight.Step^2*eye(3);flight.Step*eye(3)]', ...
        'C','eye(6)','D','zeros(6,3)','SampleTime','flight.Step');
    wire('Acceleration/1','Point mass/1');
    block('Signal Routing/Demux','Feedback',[1040 180 1045 250],'Outputs','[3 3]');
    wire('Point mass/1','Feedback/1');
    wire('Feedback/1','Position error/2');
    wire('Feedback/2','Speed error/2');
    logSignal('Point mass/1','state',[980 60 1080 95]);
    logSignal('Actuator/1','thrust',[700 60 800 95]);
    logSignal('Demand/1','demand',[505 60 605 95]);
catch e
    close_system(model,0);
    rethrow(e)
end

    function block(lib,name,pos,varargin)
        add_block(['simulink/' lib],[model '/' name],'Position',pos,varargin{:});
    end
    function wire(src,dst)
        add_line(model,src,dst,'autorouting','on');
    end
    function logSignal(src,name,pos)
        block('Sinks/To Workspace',name,pos,'VariableName',name,'SaveFormat','Array');
        wire(src,[name '/1']);
    end
end
