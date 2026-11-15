def world_run_settings(custom_data: str) -> tuple[str, bool]:
    """Read the backward-compatible world-local duration/demo policy."""
    entries = [entry.strip() for entry in custom_data.split(";") if entry.strip()]
    if not entries:
        return "", False
    duration = entries[0]
    continue_after_invalidation = False
    for entry in entries[1:]:
        key, separator, value = entry.partition("=")
        if separator != "=" or key.strip() != "continue_after_pacing_invalidation":
            raise RuntimeError(
                "Supervisor customData entries after the duration must be "
                "continue_after_pacing_invalidation=true or false."
            )
        normalized = value.strip().lower()
        if normalized not in {"true", "false"}:
            raise RuntimeError(
                "continue_after_pacing_invalidation must be true or false."
            )
        continue_after_invalidation = normalized == "true"
    return duration, continue_after_invalidation
