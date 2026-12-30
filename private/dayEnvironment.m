function env = dayEnvironment()
%DAYENVIRONMENT Record host metadata without recording host or user names.
env.MATLAB = version;
env.Platform = computer;
env.CPU = getenv('PROCESSOR_IDENTIFIER');
env.LogicalProcessors = NaN;
env.RAM_GiB = NaN;
if ispc
    env.CPU = winqueryreg('HKEY_LOCAL_MACHINE', ...
        'HARDWARE\DESCRIPTION\System\CentralProcessor\0','ProcessorNameString');
    env.Platform = char(System.Environment.OSVersion.VersionString);
    env.LogicalProcessors = double(System.Environment.ProcessorCount);
    [~,mem] = memory;
    env.RAM_GiB = mem.PhysicalMemory.Total/2^30;
end
products = ver;
needed = ismember({products.Name},{'UAV Toolbox','Navigation Toolbox','Robotics System Toolbox'});
env.Toolboxes = rmfield(products(needed),{'Date','Release'});
end
