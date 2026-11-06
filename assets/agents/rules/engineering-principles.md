# Engineering Principles

Core software engineering principles that apply to every part of the codebase.

## DRY — Don't Repeat Yourself

- If the same logic exists in two or more places, extract it into a shared function, class, or module
- Duplication means every bug fix and change must be applied in multiple places — one will be missed
- But: don't DRY things that are only superficially similar — two functions that happen to look alike but serve different purposes should stay separate
- The test: if one copy changes, must the other change too? If yes, extract. If no, they're independent — leave them alone

## YAGNI — You Aren't Gonna Need It

- Don't build for hypothetical future requirements — build for what's needed now
- Don't add configuration options "in case someone needs it later"
- Don't build abstractions for a single use case — wait until you have 2-3 concrete cases before generalizing
- Features that "might be useful someday" cost maintenance today and may never be used
- If you're wrong and do need it later, building it then (with real requirements) produces a better design than guessing now

## KISS — Keep It Simple

- The simplest solution that meets the requirements is the best solution
- Complexity must be justified by concrete requirements, not theoretical benefits
- If you can't explain your solution in a short paragraph, it's probably too complex
- Clever code is not good code — readable, obvious code is good code
- When choosing between two approaches, prefer the one that's easier to understand and debug

## Single Responsibility Principle

- Every function does one thing and does it well
- Every class/module has one reason to change
- If a function name contains "and" (e.g., `validateAndSave`), it's doing too much — split it

## Code Smells — Recognize and Fix

- **Long functions** (>40 lines): Break into named sub-functions
- **Deep nesting** (>3 levels): Use early returns, extract helpers, or restructure
- **God objects**: Classes/modules that know or do too much — split by responsibility
- **Feature envy**: A function that uses more data from another module than its own — move it
- **Primitive obsession**: Passing raw strings/numbers everywhere instead of domain types (e.g., `user_id: String` everywhere instead of a `UserId` type)
- **Shotgun surgery**: One change requires edits across many files — indicates poor cohesion, consolidate related logic
- **Boolean blindness**: Functions with multiple boolean params (`fn(true, false, true)`) — consider using enum arguments or separate functions.

## Modularity & Reuse

- Design modules with clear boundaries and minimal interfaces — the less one module knows about another, the better
- Expose only what's needed: public API should be small, internal implementation can be complex
- Shared utilities belong in a `common/` or `core/` layer — not duplicated in each feature
- Reusable code must be genuinely reusable: if it requires 5 parameters and 3 config flags to work for different callers, it's not reusable — it's coupled

## Naming

- Names should reveal intent.
- Functions: verb + noun — `calculate_total`, `send_notification`, `validate_email`
- Booleans: `is_`, `has_`, `can_`, `should_` prefix — `is_active`, `has_permission`, `can_edit`, `should_abort`
- Constants, enum: follow rust naming conventions.
- Avoid abbreviations unless universally understood (`id`, `url`, `api` are fine; `usr`, `msg`, `btn` are not)
- Name things for what they represent, not how they're implemented: `userCache` — not `redisHashMap`
- Always apply language naming norms which take precedence over the above.
- Use naming already used by the standard library when applicable so that readers can guess what the code
  will do without reading the entire function.
- If two or more structure members have the same prefix or two or more arguments are always used together, create a struct for them.

## Composition Over Inheritance

- Prefer composing objects/functions from smaller pieces over building deep class hierarchies
- Inheritance creates tight coupling — changes to parent classes ripple to all children
- Use interfaces/protocols to define contracts, composition to assemble behavior
- Mixins and multiple inheritance create complexity — prefer explicit delegation

## Dependency Injection

- Functions/classes should receive their dependencies as parameters, not create them internally
- This makes code testable (inject mocks), flexible (swap implementations), and explicit (dependencies are visible in the signature)
- Framework-provided DI (FastAPI `Depends`, Spring `@Inject`, etc.) is preferred over manual wiring

## Defensive Programming — At Boundaries Only

- Validate at system boundaries: user input, API requests, external service responses, file reads.
- Use options, avoid null-checking, or zero-checking for optional variables.
- Trust internal code: don't re-validate data that was already validated at the boundary
- Internal functions can assume their callers send valid data — that's the caller's contract
- Excessive internal validation adds noise and hides the actual business logic
- Try and avoid temporal coupling when possible.  If two lines of code cannot be re-ordered then they are temporally coupled.
