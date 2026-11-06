# Error Handling

Rules for consistent, debuggable, user-friendly error handling across the stack.

## Structured Error Responses

- Avoid using error codes as return values, use result objects for success/error and use well defined error types (enums, etc)

## No Silent Swallowing

- Never use empty `if` / `match` blocks that discard errors.
- Log the original error before converting to a user-friendly message — debugging needs the real cause
  provide enough context in logs to help with debugging.
- Avoid unhandled exceptions or panics.

## Fail Fast, Fail Loudly

- Validate inputs at system boundaries (API handlers, form submissions) before processing
- Fail on the first error, don't accumulate partial results from invalid input
- In development: surface errors visibly (console, toast, error page) — never hide them
- In production: log errors with full context (request ID, user ID, input data), return safe user-facing messages

## Error Context

- Log messages should use a format like this: "<message>. value1: <value1>, ...". do not mix message text and values, always single-quote string values.
- When logging errors, include: what operation was attempted, what input was provided, what state the system was in
- Wrap low-level errors with domain context: instead of "connection refused", return "Failed to save user profile: database unavailable"
- Use error codes that help identify the source: `USER_NOT_FOUND`, `PAYMENT_DECLINED`, `RATE_LIMITED` — not generic `ERROR` or `FAILED`
- Example of a bad error messages: 
  'file not found' without the name of the file.
  'unexpected error' with no context or state to help the user
  'parse error' without saying what the value being parsed was, and what it was trying to be parsed into.
  'unhandled exception' or 'panic'.
