/****************************************************************************
** Copyright (c) 2026, Fougue Ltd. <http://www.fougue.pro>
** All rights reserved.
** See license at https://github.com/fougue/mayo/blob/master/LICENSE.txt
****************************************************************************/

#pragma once

#include <string>
#include <string_view>

namespace Mayo {

class StringCache {
public:
    StringCache();
    ~StringCache();

    unsigned poolSize() const;
    void setPoolSize(unsigned s);

    void clear();

    std::string_view add(const std::string& str, bool* alreadyCached = nullptr);

private:
    void createPimpl();
    struct Pimpl;
    Pimpl* d = nullptr;
};

} // namespace Mayo
