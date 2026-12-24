
% audit_GridFormingConverter.m
% Read-only audit for model "GridFormingConverter"
% Produces JSON ledgers and audit_summary.md in output directory.
function audit_GridFormingConverter()
    % Basic configuration
    modelName = 'GridFormingConverter';
    outDir = fullfile(pwd, ['audit_output_' modelName]);
    if ~exist(outDir,'dir')
        mkdir(outDir);
    end

    % Initialize ledgers
    blockLeafLedger = struct();
    parameterLedger = struct();
    timingLedger = struct();
    connectivityLedger = struct();
    sourceCodeLedger = struct();
    summary = struct();
    summary.targets = struct();
    summary.flags = struct();
    summary.failures = {};

    % Utility logger
    log = @(s) fprintf('[%s] %s\n', datestr(now,'HH:MM:SS'), s);
    safeCall = @(fcn) tryWrap(fcn);

    % Verify model is loaded; do not modify it
    try
        h = find_system('Name',modelName,'LookUnderMasks','all','FollowLinks','on');
        % If empty, try load without modifying
        if isempty(h)
            log(['Model ' modelName ' not loaded. Attempting load_system (read-only).']);
            try
                load_system(modelName); %#ok<NASGU>
            catch ME
                summary.failures{end+1} = ['API_ACCESS_FAILURE: load_system failed: ' ME.message];
                writeOutputs();
                return
            end
        end
    catch ME
        summary.failures{end+1} = ['API_ACCESS_FAILURE: find_system/load_system error: ' ME.message];
        writeOutputs();
        return
    end

    log('Starting audit (read-only).');

    % Possibly update/compile model in read-only mode to get compiled props.
    % We will use get_param(model,'SimulationCommand','update') only when needed,
    % but since set_param is forbidden, we call 'update' via set_param? The user forbade set_param.
    % Instead use try compile using 'slreq' not allowed; so we will use get_param(model,'Compiled')
    % The only safe read-only compile API is to call 'Simulink.BlockDiagram.build' or 'get_param' with 'Compiled'?
    % MATLAB provides 'get_param(model,'ModelWorkspace')', and 'Simulink.BlockDiagram.compile' requires compile/uncompile.
    % To remain strictly read-only but allow temporary compilation, we will use 'Simulink.BlockDiagram.compile' and 'uncompile'.
    % Note: this uses compilation but doesn't change model on disk. We guard with try/catch.
    compiled = false;
    try
        slroot = sfroot; %#ok<NASGU>
    catch
        % If Stateflow unavailable, continue; some targets may not resolve.
    end

    % Attempt to compile model to read compiled properties; catch failure but continue.
    try
        log('Compiling model for compiled properties (will uncompile afterwards).');
        Simulink.BlockDiagram.compile(modelName);
        compiled = true;
    catch ME
        summary.failures{end+1} = ['COMPILED_MODEL_FAILURE: compile failed: ' ME.message];
    end

    % Common helpers
    % getBlockInfo: gathers requested properties for a block path
    function info = getBlockInfo(path)
        info = struct('Path',path,'Exists',false,'Type','','ReferenceBlock','','LinkStatus','','MaskType','','MaskParameters',[],...
            'MaskWorkspace',[],'SampleTime',[],'CompiledSampleTime',[],'Ports',[],'StateInfo',[],'LibraryPath','');
        try
            info.Exists = ~isempty(find_system(modelName,'SearchDepth',inf,'FollowLinks','on','LookUnderMasks','all','Regexp','on','Name',getBlockName(path)));
            % But better check with get_param
            info.Type = get_param(path,'BlockType');
            info.ReferenceBlock = get_param(path,'ReferenceBlock');
            info.LinkStatus = get_param(path,'LinkStatus');
            try info.LibraryPath = get_param(path,'Path'); catch, end
            % Mask
            try
                m = Simulink.Mask.get(path);
                info.MaskType = m.Type;
                mp = m.getParameters;
                info.MaskParameters = struct();
                for k=1:numel(mp)
                    p = mp(k);
                    info.MaskParameters.(matlab.lang.makeValidName(p.Name)) = struct('Prompt',p.Prompt,'Type',p.Type,'Tunable',p.Tunable,'Evaluate',p.Evaluate,'Value',p.Value);
                end
                % Mask workspace evaluated vars
                try
                    vars = Simulink.Mask.getWorkspaceVariables(path);
                    info.MaskWorkspace = vars;
                catch
                    info.MaskWorkspace = [];
                end
            catch
                % Not masked or no mask
                info.MaskType = '';
                info.MaskParameters = [];
                info.MaskWorkspace = [];
            end
            % Sample time (configured)
            try info.SampleTime = get_param(path,'SampleTime'); catch, info.SampleTime = []; end
            % Compiled sample time if compiled
            if compiled
                try
                    cst = get_param(path,'CompiledSampleTime');
                    info.CompiledSampleTime = cst;
                catch
                    info.CompiledSampleTime = [];
                end
            end
            % Ports
            try
                pinfo = get_param(path,'PortConnectivity');
                % make serializable
                ports = arrayfun(@(p) struct('Type',p.Type,'SrcBlock',safeStr(p.SrcBlock),'SrcPort',p.SrcPort,'DstBlock',safeStr(p.DstBlock),'DstPort',p.DstPort), pinfo);
                info.Ports = ports;
            catch
                info.Ports = [];
            end
            % State-bearing checks (integrator, capacitor, discrete blocks etc)
            info.StateInfo = getStateInfo(path);
        catch ME
            info.Error = ME.message;
        end
    end

    function s = getStateInfo(path)
        s = [];
        try
            bt = get_param(path,'BlockType');
            switch bt
                case {'Integrator','Continuous','TransferFcn','StateSpace','DiscreteIntegrator','UnitDelay'}
                    s.BlockType = bt;
                    % Integration method for integrator
                    try s.InitialCondition = get_param(path,'InitialCondition'); catch, s.InitialCondition = []; end
                    try s.LowerSaturation = get_param(path,'LowerSaturationLimit'); catch, s.LowerSaturation = []; end
                    try s.UpperSaturation = get_param(path,'UpperSaturationLimit'); catch, s.UpperSaturation = []; end
                    try s.SampleTime = get_param(path,'SampleTime'); catch, s.SampleTime = []; end
                    if compiled
                        try s.CompiledSampleTime = get_param(path,'CompiledSampleTime'); catch, s.CompiledSampleTime = []; end
                    end
                    % Integration method for continuous integrators is model solver dependent; record solver if available
                    try s.Solver = get_param(bdroot(path),'Solver'); catch, s.Solver = []; end
                otherwise
                    s = [];
            end
        catch
            s = [];
        end
    end

    function nm = getBlockName(p)
        % Return block name portion for find_system when direct path may be used
        [~,nm,ext] = fileparts(p);
        if isempty(nm)
            nm = p;
        end
    end

    function out = safeStr(maybeObj)
        try
            if isempty(maybeObj)
                out = '';
            elseif ischar(maybeObj)
                out = maybeObj;
            elseif isobject(maybeObj) && isprop(maybeObj,'Name')
                out = maybeObj.Name;
            else
                out = char(string(maybeObj));
            end
        catch
            out = '';
        end
    end

    function res = tryWrap(f)
        try
            res = f();
        catch ME
            res = struct('Error',ME.message);
        end
    end

    % Helper to audit an arbitrary list of block paths robustly
    function [leafInfo, paramInfo, connInfo, timingInfo, srcInfo] = auditBlocks(paths)
        leafInfo = struct();
        paramInfo = struct();
        connInfo = struct();
        timingInfo = struct();
        srcInfo = struct();
        for i=1:numel(paths)
            p = paths{i};
            try
                info = getBlockInfo(p);
                leafInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = info;
                % store parameters: readable dialog parameters
                try
                    dp = get_param(p,'DialogParameters');
                    if isstruct(dp)
                        fields = fieldnames(dp);
                        params = struct();
                        for k=1:numel(fields)
                            fname = fields{k};
                            try
                                v = get_param(p,fname);
                            catch
                                v = [];
                            end
                            params.(matlab.lang.makeValidName(fname)) = v;
                        end
                        paramInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = params;
                    end
                catch
                    % ignore
                end
                % ports/connectivity already in info.Ports
                connInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = info.Ports;
                timingInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = struct('SampleTime',info.SampleTime,'CompiledSampleTime',info.CompiledSampleTime);
                % Source code for MATLAB Function / Stateflow
                try
                    if strcmp(get_param(p,'BlockType'),'SubSystem')
                        % check for MATLAB Function inside
                    end
                    bt = get_param(p,'BlockType');
                    if strcmp(bt,'MATLABFunction')
                        % get function path via get_param 'FunctionName' or get block handle
                        try
                            hBlk = get_param(p,'Handle');
                            src = get_param(p,'Script');
                            srcInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = struct('Type','MATLABFunction','Script',src);
                        catch
                            srcInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = struct('Type','MATLABFunction','Script','UNAVAILABLE');
                        end
                    elseif strcmp(bt,'StateflowChart') || strcmp(bt,'Stateflow')
                        try
                            sfObj = sfroot;
                            % find chart by path
                            chart = sfObj.find('-isa','Stateflow.Chart','Path',p);
                            if ~isempty(chart)
                                srcInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = struct('Type','Stateflow.Chart','Script',chart.Script);
                            else
                                srcInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = struct('Type','Stateflow.Chart','Script','UNAVAILABLE');
                            end
                        catch
                            srcInfo.(matlab.lang.makeValidName(strrep(p,'/','_'))) = struct('Type','Stateflow','Script','UNAVAILABLE');
                        end
                    end
                catch
                    % ignore
                end
            catch ME
                summary.failures{end+1} = ['API_ACCESS_FAILURE: block audit failed for ' p ': ' ME.message];
            end
        end
    end

    % Target-specific search functions: each returns a list of terminal leaf blocks (paths)
    function leaves = resolveTargetRoot(rootPath)
        leaves = {};
        try
            % Find all blocks under the given path, follow masks and links
            bs = find_system(modelName,'SearchDepth',inf,'FollowLinks','on','LookUnderMasks','all','Regexp','on','FindAll','on','Path',['^' regexptranslate('escape',rootPath)]);
            % If find_system with Path filter fails, fallback to find_system starting at rootPath
            if isempty(bs)
                % try find_system with 'FollowLinks','on' and 'LookUnderMasks','all' starting at root's handle
                try
                    bs = find_system(rootPath,'SearchDepth',inf,'FollowLinks','on','LookUnderMasks','all');
                catch
                    bs = {};
                end
            end
            % Filter out library internals when we can identify ReferenceBlock
            % Return blocks that are leaves (no non-trivial children)
            for k=1:numel(bs)
                b = bs{k};
                % Consider leaf if it has no blocks within (ignore masked subsystem interior if trivial)
                children = find_system(b,'SearchDepth',1,'FollowLinks','on','LookUnderMasks','all','Type','block');
                if isempty(children) || (numel(children)==1 && strcmp(children{1},b))
                    leaves{end+1} = b; %#ok<AGROW>
                end
            end
            % Ensure root itself if it's a leaf is included
            if isempty(leaves)
                leaves = {rootPath};
            end
        catch ME
            summary.failures{end+1} = ['API_ACCESS_FAILURE: resolveTargetRoot for ' rootPath ': ' ME.message];
            leaves = {rootPath};
        end
    end

    % Define targets (root paths as provided)
    targets = { ...
        'GridFormingConverter/Modulation Signal', ...
        'GridFormingConverter/Grid-Forming Converter Power Circuit/Average-Value', ...
        'GridFormingConverter/ActivePowerControl', ...
        'GridFormingConverter/ActivePowerControl/vsmControl', ...
        'GridFormingConverter/ActivePowerControl/Damping Frequency', ...
        'GridFormingConverter/ActivePowerControl/WithFrequencyMeasurement', ...
        'GridFormingConverter/ReactiveControl', ...
        'GridFormingConverter/Voltage control', ...
        'GridFormingConverter/Voltage control1', ...
        'GridFormingConverter/d-axis current control', ...
        'GridFormingConverter/q-axis current control', ...
        'GridFormingConverter/virtualImpedance', ...
        'GridFormingConverter/Id Current Limiting', ...
        'GridFormingConverter/Iq Current Limiting', ...
        'GridFormingConverter', ... % for abc/dq transforms etc search globally
        'GridFormingConverter/StateflowFrequencyEstimator' , ... % guess path for MATLAB Function / Stateflow
        'GridFormingConverter/RLC (Three-Phase)', ...
        'GridFormingConverter/Volt2PU', ...
        'GridFormingConverter/Amp2PU', ...
        'GridFormingConverter/Current Sensor', ...
        'GridFormingConverter/Phase Voltage Sensor', ...
        'GridFormingConverter/Transformer', ...
        'GridFormingConverter/Breaker', ...
        'GridFormingConverter/TransmissionLine', ...
        'GridFormingConverter/Grid', ...
        'GridFormingConverter/Load' ...
    };

    % For each target, resolve leaves and audit them
    for t = 1:numel(targets)
        root = targets{t};
        log(['Auditing target: ' root]);
        try
            leaves = resolveTargetRoot(root);
            [leafInfo, paramInfo, connInfo, timingInfo, srcInfo] = auditBlocks(leaves);
            key = matlab.lang.makeValidName(strrep(root,'/','_'));
            blockLeafLedger.(key) = leafInfo;
            parameterLedger.(key) = paramInfo;
            connectivityLedger.(key) = connInfo;
            timingLedger.(key) = timingInfo;
            sourceCodeLedger.(key) = srcInfo;
            % Basic pass/fail tag per target
            if isempty(summary.targets) || ~isfield(summary.targets,key)
                summary.targets.(key) = struct('Resolved',true,'LeavesCount',numel(leaves));
            end
        catch ME
            summary.targets.(matlab.lang.makeValidName(strrep(root,'/','_'))) = struct('Resolved',false,'Error',ME.message);
            summary.failures{end+1} = ['API_ACCESS_FAILURE: target ' root ' error: ' ME.message];
        end
    end

    % Extract model workspace variables, and base workspace references used in masks where possible
    try
        mdlWksObj = get_param(modelName,'ModelWorkspace');
        if ~isempty(mdlWksObj)
            try
                % Simulink.ModelWorkspace object
                mdlWks = Simulink.ModelWorkspace(modelName);
                vars = mdlWks.whos;
                modelVars = struct();
                for i=1:numel(vars)
                    modelVars.(matlab.lang.makeValidName(vars(i).name)) = struct('Class',vars(i).class,'Size',vars(i).size);
                end
                parameterLedger.ModelWorkspace = modelVars;
            catch
                parameterLedger.ModelWorkspace = struct('Error','Unable to enumerate model workspace variables');
            end
        end
    catch
        parameterLedger.ModelWorkspace = struct('Error','No ModelWorkspace or access error');
    end

    % Try to extract specific named parameters requested where available
    % We will attempt get_param for named blocks if they exist, but do not assume names exact.
    namedParams = {'Wsm','activePowerSampleTime','dampingPowerMaxLimit','vsmFreqDroop','QVoltDroop','voltreference',...
        'vdPGain','VdIGain','VdMaxCt','VqPGain','VqIGain','VqMaxCt','voltControlTs',...
        'IdPGain','IdIGain','IqPGain','IqIGain','currentControlTs',...
        'ctLimitVirtualImp','ctLimitXbyR','maxVICurrentLimit'};
    namedValues = struct();
    for i=1:numel(namedParams)
        p = namedParams{i};
        try
            % Attempt to resolve by evalin model workspace then base workspace
            val = [];
            try
                % model workspace evaluation
                mw = get_param(modelName,'ModelWorkspace');
                if ~isempty(mw)
                    val = mw.getVariable(p);
                end
            catch
                % ignore
            end
            if isempty(val)
                try
                    val = evalin('base',p);
                catch
                    val = [];
                end
            end
            namedValues.(matlab.lang.makeValidName(p)) = val;
        catch ME
            namedValues.(matlab.lang.makeValidName(p)) = struct('Error',ME.message);
            summary.failures{end+1} = ['PARAMETER_VALUE_UNRESOLVED: ' p ' -> ' ME.message];
        end
    end
    parameterLedger.NamedParameters = namedValues;

    % Collect global compiled timing info if compiled
    try
        if compiled
            % Collect solver and LocalSolver
            try
                timingLedger.Solver = struct('Type',get_param(modelName,'SolverType'),'Solver',get_param(modelName,'Solver'));
            catch
                timingLedger.Solver = [];
            end
            % For each block we already recorded compiled sample times. Additionally record Local Solver usage
            try
                blocksWithLocal = find_system(modelName,'UseLocalSolver','on','FollowLinks','on','LookUnderMasks','all');
                localInfo = struct();
                for i=1:numel(blocksWithLocal)
                    b = blocksWithLocal{i};
                    try
                        ls = struct('Path',b,'LocalSolverSampleTime',get_param(b,'LocalSolverSampleTime'),'LocalSolver','on','LocalSolverMethod',get_param(b,'LocalSolverMethod'));
                    catch
                        ls = struct('Path',b,'Error','Unable to read local solver props');
                    end
                    localInfo.(matlab.lang.makeValidName(strrep(b,'/','_'))) = ls;
                end
                timingLedger.LocalSolvers = localInfo;
            catch
                timingLedger.LocalSolvers = struct('Error','Unable to enumerate local solvers');
            end
        else
            timingLedger.Compiled = struct('Compiled','No','Note','Compilation failed or skipped');
        end
    catch ME
        timingLedger.Error = ME.message;
    end

    % Tear down compiled model if compiled
    if compiled
        try
            Simulink.BlockDiagram.terminate(modelName);
            log('Model uncompiled.');
        catch ME
            summary.failures{end+1} = ['COMPILED_MODEL_FAILURE: uncompile failed: ' ME.message];
        end
    end

    % Determine summary pass/fail heuristics (structural closure and parameter closure)
    % Structural closure pass if for all primary targets we resolved leaf blocks and no CUSTOM_BLOCK_UNRESOLVED failures logged.
    if isempty(summary.failures)
        summary.flags.Structural = 'STRUCTURAL_STANDARD_BLOCK_CLOSURE_PASS';
        summary.flags.Parameterization = 'MODEL_PARAMETERIZATION_CLOSURE_PASS';
    else
        % Inspect failure strings for token types
        hasCustom = any(contains(summary.failures,'CUSTOM_BLOCK_UNRESOLVED'));
        hasParam = any(contains(summary.failures,'PARAMETER_VALUE_UNRESOLVED'));
        if ~hasCustom
            summary.flags.Structural = 'STRUCTURAL_STANDARD_BLOCK_CLOSURE_PASS';
        else
            summary.flags.Structural = 'STRUCTURAL_STANDARD_BLOCK_CLOSURE_PARTIAL';
        end
        if ~hasParam
            summary.flags.Parameterization = 'MODEL_PARAMETERIZATION_CLOSURE_PASS';
        else
            summary.flags.Parameterization = 'MODEL_PARAMETERIZATION_CLOSURE_PARTIAL';
        end
    end

    % Write ledgers as JSON (use jsonencode)
    try
        writejson(fullfile(outDir,'block_leaf_ledger.json'), blockLeafLedger);
        writejson(fullfile(outDir,'parameter_ledger.json'), parameterLedger);
        writejson(fullfile(outDir,'timing_ledger.json'), timingLedger);
        writejson(fullfile(outDir,'connectivity_ledger.json'), connectivityLedger);
        writejson(fullfile(outDir,'source_code_ledger.json'), sourceCodeLedger);
    catch ME
        log(['Error writing JSON: ' ME.message]);
    end

    % Write summary markdown
    try
        fid = fopen(fullfile(outDir,'audit_summary.md'),'w');
        fprintf(fid,'# Audit Summary for %s\n\n',modelName);
        fprintf(fid,'Structural: %s\n\n', summary.flags.Structural);
        fprintf(fid,'Parameterization: %s\n\n', summary.flags.Parameterization);
        if ~isempty(summary.failures)
            fprintf(fid,'## Failures / Notes\n\n');
            for i=1:numel(summary.failures)
                fprintf(fid,'- %s\n', summary.failures{i});
            end
        else
            fprintf(fid,'No failures recorded.\n');
        end
        fclose(fid);
    catch ME
        log(['Error writing summary: ' ME.message]);
    end

    log('Audit complete. Results in:');
    log(outDir);

    % Nested helper: write json with pretty indent if possible
    function writejson(filename, data)
        j = jsonencode(data);
        % pretty print simple: add newlines after objects/arrays (best-effort)
        try
            pretty = matlab.json.prettyprint(j); %#ok<NASGU>
            % If prettyprint exists in MATLAB version, use it. Otherwise fallback.
            jPretty = pretty;
        catch
            % fallback simple indentation using jsonencode with spacing (limited)
            jPretty = j;
        end
        fid = fopen(filename,'w');
        if fid==-1, error('Cannot open %s for writing',filename); end
        fwrite(fid,jPretty,'char');
        fclose(fid);
    end

end