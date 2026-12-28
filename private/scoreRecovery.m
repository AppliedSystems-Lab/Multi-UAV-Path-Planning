function [row,plan] = scoreRecovery(log,baseline,sv,threshold,margin,options)
if baseline.UpdatedResolved
    plan = recoverFinalLeg(log.Flight,1,log.Reports,baseline.LastDecision_s,sv,threshold,margin, ...
        Outage=options.Outage,MaxAge=options.MaxAge,MaxWait=options.MaxWait,Sites=options.Sites);
else
    % A failed dispatch has no approved flight on which to start recovery.
    plan = struct("Outcome","unresolved","Trigger","dispatch","Reason",baseline.UpdatedAction, ...
        "Flight",log.Flight,"Wait_s",0,"Dropped",0,"History",table(),"Reports",log.Reports,"Response",[]);
end
minimum = NaN;
peer = NaN;
invalid = NaN;
finish = NaN;
if plan.Outcome~="unresolved"
    [minimum,~,peer,invalid] = scoreFlight(plan.Flight,baseline.Seed, ...
        log.ReferenceDurations_s,log.Truth,sv);
    finish = max(plan.Flight.ArrivalTimes);
    if minimum<threshold || peer<threshold || invalid
        plan.Outcome = "unresolved";
        plan.Reason = "replay violation";
        plan.History.State(end) = "unresolved";
    end
end
row = table(plan.Trigger,plan.Outcome,plan.Reason,plan.Dropped,plan.Wait_s, ...
    minimum,peer,double(invalid),finish,plan.Outcome=="delivered", ...
    VariableNames=["RecoveryTrigger","RecoveryOutcome","RecoveryReason","DroppedReports", ...
    "RecoveryWait_s","RecoveryMin_m","RecoveryFleetMin_m","RecoveryMapInvalid", ...
    "RecoveryFinish_s","RecoveryPassed"]);
end
