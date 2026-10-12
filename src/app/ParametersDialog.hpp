// The parameters table: every named value in the document, in one place.
//
// A user parameter is a name and an expression -- "thickness = 3",
// "width = thickness * 12" -- and anything in the model can be written in
// terms of it. The second list is every sketch dimension, with the name to
// refer to it by from outside its own sketch.
#pragma once

#include <QDialog>

#include "Document.hpp"

class QLabel;
class QTableWidget;

class ParametersDialog : public QDialog {
  Q_OBJECT
public:
  ParametersDialog(fc::Document& doc, QWidget* parent = nullptr);

  // Add or change one, as the table does. Returns what is wrong, or empty.
  QString setParameter(const QString& name, const QString& expression);
  int userRowCount() const;
  // Name, expression, value, comment and favourite of every user parameter,
  // as CSV; and read such a file back (returns how many were set).
  bool exportCsv(const QString& path) const;
  int importCsv(const QString& path, QString* error = nullptr);
  // What refers to a parameter by name: features, sketch dimensions, other
  // parameters.
  QStringList usedBy(const QString& name) const;
  // Rows shown: those whose name, expression or comment contains `text`,
  // and only favourites when asked.
  void setFilter(const QString& text, bool favouritesOnly = false);
  int visibleUserRows() const;

signals:
  void documentChanged();

private:
  void reload();
  fc::Document& myDoc;
  QTableWidget* myUser = nullptr;
  QTableWidget* myDims = nullptr;
  QTableWidget* myModel = nullptr;
  std::vector<std::pair<fc::FeatureId, std::string>> myModelRows;
public:
  // Set a feature's length or angle by expression, as the model table does.
  QString setModelParameter(fc::FeatureId id, const std::string& param, const QString& expression);
  int modelRowCount() const;
private:
  QLabel*       myError = nullptr;
  bool          myLoading = false;
  QString       myFilter;
  bool          myFavOnly = false;
  void applyFilter();
};
