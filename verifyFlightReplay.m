function [summary,traces] = verifyFlightReplay(options)
%VERIFYFLIGHTREPLAY Compare planned motion and phase power to a feedback loop.
% UseSimulink=false runs an equivalent difference equation in MATLAB alone.
arguments
    options.UseSimulink (1,1) logical = true
    options.SaveResults (1,1) logical = false
end
cases = flightReplayCases();
rows = cell(numel(cases),1);
if options.UseSimulink
    model = buildFlightReplayModel();
    cleanup = onCleanup(@() close_system(model,0));
    workspace = get_param(model,'ModelWorkspace');
    engine = "Simulink";
else
    engine = "MATLAB";
end
for j = 1:numel(cases)
    c = cases(j);
    [dx,dv,da] = trackingOffsets(c.Time,0.6*c.Wind);
    prediction = measure(c,c.X+dx,c.V+dv,c.A+da);
    [state,thrust,demand] = feedbackLoop(c);
    if options.UseSimulink
        assignin(workspace,'flight',c);
        out = sim(model);
        difference = [state thrust demand]-[out.state out.thrust out.demand];
        assert(all(abs(difference)<1e-8,'all'),"UAV:Replay:Mismatch", ...
            "Simulink and MATLAB disagree for %s. Maximum difference %.3g.", ...
            c.Name,max(abs(difference),[],'all'))
        state = out.state;
        thrust = out.thrust;
        demand = out.demand;
    end
    x = state(:,1:3);
    v = state(:,4:6);
    a = thrust+0.6*(c.Wind+c.V-v);
    replay = measure(c,x,v,a);

    % The phase table already prices nominal flight. Replace just the
    % estimated positive translational work, with no regenerative braking.
    mass = c.DryMass+c.Payload;
    energy = estimateDeliveryEnergy(table(c.Time,c.Phase,repmat(c.Payload,size(c.Time)), ...
        VariableNames=["Time_s","Phase","Payload_kg"]));
    correction = mass/0.75*(max(0,sum(thrust.*v,2))-max(0,sum(c.A.*c.V,2)));
    delta = [0;cumsum(correction(1:end-1).*diff(c.Time))]/3600;
    limited = any(abs(demand)>c.Force/mass+1e-10,2);
    clipped = sum(limited(1:end-1))*c.Step;
    rows{j} = table(c.Name,engine,c.Payload,c.Force,clipped, ...
        prediction.Peak,replay.Peak,prediction.Brake,replay.Brake, ...
        prediction.Delay,replay.Delay,energy.Used_Wh,energy.Used_Wh+delta(end), ...
        VariableNames=["Case","Engine","Payload_kg","Force_N","Saturated_s", ...
        "PredictedPeak_m","ReplayPeak_m","PredictedBrake_m","ReplayBrake_m", ...
        "PredictedDelay_s","ReplayDelay_s","Predicted_Wh","Replay_Wh"]);
    traces(j) = struct("Input",c,"Position",x,"Velocity",v,"Acceleration",a, ...
        "PredictedError",prediction.Error,"ReplayError",replay.Error, ...
        "Limited",limited,"Delta_Wh",delta); %#ok<AGROW>
end
summary = vertcat(rows{:});
if options.SaveResults
    assert(options.UseSimulink,"UAV:Replay:Export","Use Simulink to publish the comparison.")
    folder = fullfile(fileparts(mfilename('fullpath')),'Results');
    plotFlightReplay(traces,fullfile(folder,'figures','Flight_replay.png'));
    writetable(summary,fullfile(folder,'Flight_replay.csv'));
end
end

function [state,u,demand] = feedbackLoop(c)
% Reference implementation of the discrete Simulink blocks.
h = c.Step;
alpha = exp(-h/c.Tau);
limit = c.Force/(c.DryMass+c.Payload);
x = zeros(size(c.X));
v = x;
u = x;
demand = x;
for k = 1:numel(c.Time)
    dv = c.V(k,:)-v(k,:);
    demand(k,:) = c.A(k,:)+2*(c.X(k,:)-x(k,:))+1.4*dv;
    if k<numel(c.Time)
        target = min(limit,max(-limit,demand(k,:)));
        u(k+1,:) = alpha*u(k,:)+(1-alpha)*target;
        a = u(k,:)+0.6*(c.Wind(k,:)+dv);
        x(k+1,:) = x(k,:)+h*(v(k,:)+0.5*h*a);
        v(k+1,:) = v(k,:)+h*a;
    end
end
state = [x v];
end

function m = measure(c,x,v,a)
m.Error = vecnorm(x-c.X,2,2);
m.Peak = max(m.Error);
window = c.Time>=c.Command & c.Time<c.Depart;
start = find(window,1);
response = find(window & a(:,1)<=-1,1);
stop = find(window & v(:,1)<=0.1,1);
assert(~isempty(response) && ~isempty(stop),"UAV:Replay:Stop", ...
    "No braking response or eastward stop before diversion in %s.",c.Name)
m.Delay = c.Time(response)-c.Alert;
m.Brake = x(stop,1)-x(start,1);
end
