function c = loadConfig(source)
%LOADCONFIG Load a frozen semantic MEC instance; SHA256 refers to exact JSON bytes.
    if nargin == 0
        source = 'typical';
    end
    if isstruct(source)
        c = source;
    else
        source = char(source);
        if ~isfile(source)
            root = fileparts(fileparts(mfilename('fullpath')));
            source = fullfile(root, 'configs', [source, '.json']);
        end
        assert(isfile(source), 'cgmre_mec:ConfigMissing', 'Missing config: %s', source);
        c = jsondecode(fileread(source));
        c.source_file = source;
        c.sha256 = cgmre_mec.fileHash(source);
    end
    cgmre_mec.validateConfig(c);
end
