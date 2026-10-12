// Standard sizes: the real drills, screws and radii a size field offers.
//
// They are not built in. They are read from a JSON file anyone can edit or
// replace (Preferences > General > Standard sizes), written with a starting
// set the first time it is wanted:
//
//   { "hole":  [ {"name": "M3", "mm": 3.4}, ... ],
//     "round": [ {"name": "1", "mm": 1}, ... ] }
//
// A group is a list of sizes in millimetres, each with the name it goes by.
// Which group a field offers is decided by what the field is (a diameter
// offers "hole", a radius "round"); a group that is not in the file offers
// nothing.
#pragma once

#include <QString>
#include <QStringList>

#include <vector>

namespace standards {

struct Size { QString name; double mm = 0; };

// The file in use: the one chosen in Preferences, else the default beside the
// preferences file. Made, with the starting set, if it is not there.
QString path();
QString defaultPath();
// Write the starting set to `to` (over whatever is there). False if it cannot.
bool writeDefaults(const QString& to);
// The sizes of a group, in the order the file gives them. Read again
// whenever the file has changed.
std::vector<Size> sizes(const QString& group);
QStringList groups();
// The group a field offers, by its label: "" for none.
QString groupFor(const QString& fieldLabel);
// Why the file could not be read, or empty.
QString problem();

}  // namespace standards
