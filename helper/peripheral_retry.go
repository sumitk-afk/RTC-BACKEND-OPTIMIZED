package helper

import "time"

// PeripheralRetryNotice limits repeated messages from one peripheral retry
// loop, not the retries themselves. Each loop owns its own instance.
type PeripheralRetryNotice struct {
	lastMessage string
	lastLogged  time.Time
	suppressed  uint64
	active      bool
}

// Failure reports the first failure, a changed cause, and periodic reminders.
// The returned count is the number of duplicate messages since the previous log.
func (n *PeripheralRetryNotice) Failure(now time.Time, err error) (bool, uint64) {
	const reminderInterval = 30 * time.Second
	message := err.Error()
	if !n.active || message != n.lastMessage || now.Sub(n.lastLogged) >= reminderInterval {
		count := n.suppressed
		n.active = true
		n.lastMessage = message
		n.lastLogged = now
		n.suppressed = 0
		return true, count
	}
	n.suppressed++
	return false, 0
}

// Reset must be called after successful communication. The next failure is
// immediately visible, even if it has the same cause as the previous outage.
func (n *PeripheralRetryNotice) Reset() (bool, uint64) {
	if !n.active {
		return false, 0
	}
	count := n.suppressed
	*n = PeripheralRetryNotice{}
	return true, count
}

// NextPeripheralRetryDelay doubles a positive delay without exceeding its cap.
// The caller waits for the current delay before advancing to the next one.
func NextPeripheralRetryDelay(current, max time.Duration) time.Duration {
	if current >= max || current > max/2 {
		return max
	}
	return current * 2
}
