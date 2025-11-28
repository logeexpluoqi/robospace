/**
 * Author: luoqi
 * Created Date: 2025-05-2118:11:57
 * Last Modified: 2025-11-28 18:12:38
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#pragma once

#include <filesystem>
#include <fstream>
#include "nlohmann/json.hpp"

namespace fs = std::filesystem;

class JConfig {
public:
    using json = nlohmann::ordered_json;
    using JFolder = fs::path;
    using JFile = fs::path;
private:
    JFolder folder_;
    JFile file_;
    json jfile_;

public:
    JConfig(JFile file, JFolder folder = ".config") : folder_(folder)
    {
        if(!fs::exists(folder_)) {
            std::printf(" #! Folder \"%s\" not exist, create it ...\n", folder_.string().c_str());
            fs::create_directory(folder_);
        }

        file_ = folder_ / file;
        if(!fs::exists(file_)) {
            std::printf(" #! File \"%s\" not exist, create it ...\n", file_.string().c_str());
            std::ofstream ofs(file_);
            ofs << jfile_.dump(4) << std::endl;
            ofs.close();
        }
    }
    JConfig() = default;

    ~JConfig() = default;

    int create(JFile file, JFolder folder = ".config")
    {
        if(!fs::exists(folder_)) {
            std::printf(" #! Folder \"%s\" not exist, create it ...\n", folder_.string().c_str());
            fs::create_directory(folder_);
        }

        file_ = folder_ / file;
        if(!fs::exists(file_)) {
            std::printf(" #! File \"%s\" not exist, create it ...\n", file_.string().c_str());
            std::ofstream ofs(file_);
            ofs << jfile_.dump(4) << std::endl;
            ofs.close();
        }
        return 0;
    }

    json &load()
    {
        std::ifstream ifs(file_);
        ifs >> jfile_;
        ifs.close();
        return jfile_;
    }

    json load(JFile file)
    {
        if(!fs::exists(file)) {
            std::printf(" #! File \"%s\" not exist...\n", file.string().c_str());
            return -1;
        }
        std::ifstream ifs(file);
        json j;
        ifs >> j;
        ifs.close();
        return j;
    }

    int save(int indent = 4)
    {
        if(!fs::exists(file_)) {
            std::printf(" #! File \"%s\" not exist...\n", file_.string().c_str());
            return -1;
        }
        if(indent < 0) {
            std::printf(" #! Indent must be greater than 0...\n");
            return -1;
        }
        std::ofstream ofs(file_);
        ofs << jfile_.dump(indent) << std::endl;
        ofs.close();
        return 0;
    }

    int save(const json &j, int indent = 4)
    {
        if(!fs::exists(file_)) {
            std::printf(" #! File \"%s\" not exist...\n", file_.string().c_str());
            return -1;
        }
        this->jfile_ = j;
        save(indent);
        return 0;
    }

    int save(JFile file, int indent = 4)
    {
        if(indent < 0) {
            std::printf(" #! Indent must be greater than 0...\n");
            return -1;
        }
        if(!fs::exists(file)) {
            std::printf(" #! File \"%s\" not exist, create it ...\n", file.string().c_str());
        }
        std::ofstream ofs(file);
        ofs << jfile_.dump(indent) << std::endl;
        ofs.close();
        return 0;
    }

    bool isempty()
    {
        std::ifstream ifs(file_);
        ifs >> jfile_;
        return jfile_.empty();
    }
};
