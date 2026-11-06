# Performance

Guidelines for building performant applications without premature optimization.

## Optimize Where It Matters

- Premature optimization is waste — write correct, clean code first, then optimize measured bottlenecks
- The biggest gains usually come from algorithmic improvements and reducing I/O, not micro-optimizations

## Caching

- Cache at the right layer: HTTP cache headers, in-memory cache, CDN, database query cache
- Cache invalidation is hard — use time-based expiry (TTL) as the default strategy
- Cache reads that are frequent and expensive; don't cache cheap operations or rarely-accessed data
- Document what's cached and how it's invalidated — stale data is a feature, not a bug, when it's intentional

## Async & Concurrency

- Use async I/O for operations that wait on external resources (database, APIs, file system)
- Run independent I/O operations concurrently, not sequentially — if you need data from 3 services, fetch all 3 in parallel
- Use background jobs for operations that don't need to complete before responding (email, analytics, cleanup)
- Set timeouts on all external calls — don't let a slow third-party service hang your entire request
- Avoid blocking UI threads.
