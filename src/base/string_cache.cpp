/****************************************************************************
** Copyright (c) 2026, Fougue Ltd. <http://www.fougue.pro>
** All rights reserved.
** See license at https://github.com/fougue/mayo/blob/master/LICENSE.txt
****************************************************************************/

#include "string_cache.h"

#include <algorithm>
#include <list>
#include <unordered_set>

namespace Mayo {

constexpr unsigned defaultPoolSize = 512 * 1024; // 512KB

struct StringCache::Pimpl {
    std::list<std::string> stringPools;
    std::unordered_set<std::string_view> stringCache;
    unsigned poolSize = defaultPoolSize;
};

StringCache::StringCache()
{
}

StringCache::~StringCache()
{
    delete d;
}

void StringCache::createPimpl()
{
    if (!d)
        d = new Pimpl;
}

unsigned StringCache::poolSize() const
{
    return d ? d->poolSize : defaultPoolSize;
}

void StringCache::setPoolSize(unsigned s)
{
    this->createPimpl();
    d->poolSize = s > 0 ? s : defaultPoolSize;
}

void StringCache::clear()
{
    d->stringPools.clear();
    d->stringCache.clear();
}

std::string_view StringCache::add(const std::string& str, bool* alreadyCached)
{
    this->createPimpl();

    // Look cache
    {
        auto it = d->stringCache.find(str);
        if (it != d->stringCache.cend()) {
            if (alreadyCached)
                *alreadyCached = true;

            return *it;
        }
    }

    // Allocate new pool if `str` doesn't fit in current pool
    if (d->stringPools.empty()
        || (d->stringPools.back().capacity() - d->stringPools.back().size()) < str.size()
       )
    {
        std::string pool;
        pool.reserve(std::max(size_t(d->poolSize), str.size()));
        d->stringPools.push_back(std::move(pool));
    }

    // Append string to current pool
    std::string& pool = d->stringPools.back();
    const size_t poolSizeBeforeAlloc = pool.size();
    pool.append(str);
    std::string_view vstr{pool.c_str() + poolSizeBeforeAlloc, pool.size() - poolSizeBeforeAlloc};
    // Cache string
    d->stringCache.insert(vstr);
    if (alreadyCached)
        *alreadyCached = false;

    return vstr;
}

} // namespace Mayo

