# Tabulate Component

[![Badge](https://components.espressif.com/components/espp/tabulate/badge.svg)](https://components.espressif.com/components/espp/tabulate)

The `tabulate` component provides a nice and easy way to perform pretty-printing
of tabular data to the console or file.

The `tabulate.hpp` header provides a convenience include / wrapper around
[p-ranav/tabulate](https://github.com/p-ranav/tabulate). It also exposes
`tabulate`'s include folder, so including `tabulate.hpp` is equivalent to
including `tabulate/table.hpp`. Please see the documentation for tabulate if you
have any questions about usage beyond the examples provided here.

## Features

- `tabulate::Table` is filled with `add_row()`, and printed with `<<` to a
  stream or turned into text with `str()`.
- `format()` of the table, of a row (`table[0]`), of a cell (`table[0][1]`) or
  of a column (`table.column(1)`) sets how that part looks.
- Formats are colors, font styles, alignment, width, padding, borders and
  corners.
- Long text is wrapped at the width of its column.
- A cell can be another table.
- `tabulate/markdown_exporter.hpp` has an exporter that turns a table into
  Markdown.

## Usage

```cpp
#include <iostream>

#include "tabulate.hpp"
#include <tabulate/markdown_exporter.hpp>

tabulate::Table movies;
movies.add_row({"S/N", "Movie Name", "Estimated Budget"});
movies.add_row({"tt1979376", "Toy Story 4", "$200,000,000"});
movies.add_row({"tt3263904", "Sully", "$60,000,000"});

// right align the last column, and highlight the header
movies.column(2).format().font_align(tabulate::FontAlign::right);
movies[0]
    .format()
    .font_color(tabulate::Color::yellow)
    .font_style({tabulate::FontStyle::bold});

std::cout << movies << std::endl;

// the same table as Markdown
tabulate::MarkdownExporter exporter;
std::cout << exporter.dump(movies) << std::endl;
```

A table with many rows and columns takes a lot of memory. The example has one
that is turned off, because it only fits on a chip with external PSRAM.

## Example

The [example](./example) shows the use of the `tabulate` component to easily
create and pretty print tables to the console.
