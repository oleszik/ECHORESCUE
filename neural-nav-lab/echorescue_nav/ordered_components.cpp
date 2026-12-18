// Preserve the original ordered union/path-halving algorithm exactly.
#include <cstdint>
#include <vector>
#include <new>
extern "C" int ordered_components(std::int64_t n, std::int64_t m,
                                  const std::int64_t* edges, std::int64_t* labels) {
    if (n < 0 || m < 0) return 1;
    try {
        std::vector<std::int64_t> parent(n);
        for (std::int64_t i=0; i<n; ++i) parent[i]=i;
        auto root = [&](std::int64_t i) {
            while (parent[i]!=i) {parent[i]=parent[parent[i]]; i=parent[i];}
            return i;
        };
        for (std::int64_t j=0; j<m; ++j) {
            auto a=edges[2*j], b=edges[2*j+1];
            if (a<0 || b<0 || a>=n || b>=n) return 1;
            auto ra=root(a), rb=root(b);
            if (ra!=rb) parent[ra]=rb;
        }
        for (std::int64_t i=0; i<n; ++i) labels[i]=root(i);
        return 0;
    } catch (const std::bad_alloc&) {return 2;}
}
