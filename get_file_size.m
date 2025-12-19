function size_mb = get_file_size(filename)

%   功能：文件大小计算

    file_info = dir(filename);
    size_mb = file_info.bytes / (1024^2);
end