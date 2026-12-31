function h = fileHash(file)
    fid = fopen(file, 'rb');
    assert(fid >= 0, 'cgmre_mec:Read', 'Cannot read %s', file);
    cleanup = onCleanup(@()fclose(fid));
    bytes = fread(fid, inf, '*uint8');
    md = java.security.MessageDigest.getInstance('SHA-256');
    md.update(bytes);
    h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8'), 2).', 1, []));
end
