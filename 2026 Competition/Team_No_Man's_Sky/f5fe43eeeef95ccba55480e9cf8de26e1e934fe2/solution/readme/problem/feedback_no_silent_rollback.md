# Feedback: No Silent Rollback

Status: current project rule.

When an experiment regresses, do not quietly switch back to a known-working
configuration and present it as a fix. Record the regression, preserve the
evidence, and either keep the change disabled behind an explicit flag or revert
it with a documented reason.
