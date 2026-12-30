package configparser

import (
	"EtherCAT/helper"
	"EtherCAT/logger"
	"bufio"
	"os"
	"strings"
	"sync"
)

var (
	errFileMu     sync.Mutex
	parsedErrFile bool
	errKeyValue   map[string]string
	// errDefinitionPath is the path to the error definition file.
	// Override in tests to inject a custom file without touching the filesystem.
	errDefinitionPath = ""
)

// GetErrorString returns the description for the given error code id.
// Keep the lookup under the same lock as parsing. In particular, a failed
// parse leaves parsedErrFile false, so the next caller may replace the map.
// A successful parse is cached as before; a failed parse is still retried.
func GetErrorString(id string) string {
	errFileMu.Lock()
	if !parsedErrFile {
		err := parseErrFile()
		if err != nil {
			logger.Error(err)
		}
	}
	description, ok := errKeyValue[id]
	errFileMu.Unlock()

	if !ok {
		return "Unknown error code " + id
	}
	return description
}

func parseErrFile() error {
	path := errDefinitionPath
	if path == "" {
		path = helper.AppendWDPath("/configs/error_definition.txt")
	}
	file, err := os.Open(path)
	if err != nil {
		errKeyValue = nil
		return err
	}
	defer file.Close()

	parsed := make(map[string]string)
	scanner := bufio.NewScanner(file)
	scanner.Split(bufio.ScanLines)

	for scanner.Scan() {
		line := scanner.Text()
		// Skip comment lines (starting with /)
		if strings.HasPrefix(line, "/") {
			continue
		}
		// Skip blank lines
		if strings.TrimSpace(line) == "" {
			continue
		}
		splitted := strings.SplitN(line, ":", 2)
		// Guard against malformed lines with no colon separator.
		// Without this check, splitted[1] panics with index out of range.
		if len(splitted) < 2 {
			logger.Error("err_definition_parser: malformed line (no colon separator):", line)
			continue
		}
		parsed[strings.TrimSpace(splitted[0])] = strings.TrimSpace(splitted[1])
	}
	if err := scanner.Err(); err != nil {
		errKeyValue = nil
		return err
	}
	errKeyValue = parsed
	parsedErrFile = true
	return nil
}
