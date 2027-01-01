# Comma-Separated Value (CSV) Parsing Component

[![Badge](https://components.espressif.com/components/espp/csv/badge.svg)](https://components.espressif.com/components/espp/csv)

The `csv.hpp` header provides a convenience include / wrapper around
[p-ranav/csv2](https://github.com/p-ranav/csv2), a library that reads and writes
comma-separated values (CSV), such as tables from a spreadsheet. It also exposes
`csv2`'s include folder, so including `csv.hpp` is completely equivalent to
including both `csv2/reader.hpp` and `csv2/writer.hpp`. Please see the
documentation for csv2 if you have any questions about usage beyond the examples
provided here.

## Features

- `csv2::Reader` parses CSV text in a `std::string`. Rows and cells are found
  while you loop over them, not all at once.
- Template parameters of the reader set the delimiter, the quote character,
  whether the first row is a header, and whether cells are trimmed.
- `header()` returns the header row, and `cols()` the number of its cells.
- `read_value()` of a cell copies its text, `read_raw_value()` copies it without
  trimming it or resolving doubled quotes.
- `csv2::Writer` writes to any output stream with `write_row()` and
  `write_rows()`.

## Usage

```cpp
#include <sstream>
#include <string>
#include <vector>

#include "csv.hpp"
#include "format.hpp"

std::string csv_data = "name, year\n"
                       "first, 2023\n"
                       "second, 2024";

csv2::Reader<csv2::delimiter<','>, csv2::quote_character<'"'>,
             csv2::first_row_is_header<true>, csv2::trim_policy::trim_whitespace>
    csv;
if (csv.parse(csv_data)) {
  for (const auto row : csv) {
    for (const auto cell : row) {
      std::string value;
      cell.read_value(value);
      fmt::print("'{}' ", value);
    }
    fmt::print("\n");
  }
}

std::ostringstream stream;
csv2::Writer<csv2::delimiter<','>, std::ostringstream> writer(stream);
std::vector<std::vector<std::string>> rows = {{"a", "b"}, {"1", "2"}};
writer.write_rows(rows);
fmt::print("{}", stream.str());
```

The reader does not copy the text, so the string has to exist for as long as the
reader is used. A newline at the end of the text is read as one more, empty row.
The writer writes cells as they are, without adding quotes.

## Example

The [example](./example) shows the use of the `csv` component to read and write
CSV data.
