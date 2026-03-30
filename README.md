# HABS_CYBERSQUAD

## Style Guide

### Commit Messages

All commits must follow this format:

```
[type of change]: [explanation of change]
```

**Types of change:**
- `feat` - New feature or functionality
- `fix` - Bug fix
- `refactor` - Code restructuring without changing behavior
- `docs` - Documentation changes
- `config` - Configuration or build changes
- `style` - Formatting, whitespace, or code style changes

## Known Issues

### `mik::motor_group` does not have `setVelocity`
`mik::motor_group` does not support `setVelocity()`. Use `spin(direction, voltage, volt)` instead to control motor group speed.
