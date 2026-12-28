function battery = deliveryBattery()
%DELIVERYBATTERY Illustrative electrical loads for the delivery simulation.
% These are scenario assumptions, not measurements from an aircraft.
% Each power is the empty aircraft's draw at the battery terminals.
battery.Capacity_Wh = 120;
battery.MaxPayload_kg = 2;
battery.Payload_W_per_kg = 70;
battery.Power_W = struct("takeoff",800,"climb",700,"cruise",460, ...
    "turn",530,"hover",500,"descent",340,"landing",420);
end
