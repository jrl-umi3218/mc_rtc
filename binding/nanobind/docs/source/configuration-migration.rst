Configuration binding migration
===============================

This page describes the migration from the former Cython
``mc_rtc.Configuration`` binding to the nanobind binding. The migration
replaces generated, shallow overloads with a recursive Python conversion
layer while preserving explicit typed reads for native C++ values.

Why the binding changed
-----------------------

The Cython binding provided a Python implementation of ``Configuration.from_``
and ``Configuration.to``. It recursively handled concrete Python lists, but it
did not handle mappings and required a default value to determine the element
type when reading a list. The nanobind binding initially generated overloads
from a fixed C++ type list. That approach exposed typed operations efficiently,
but it did not cover dictionaries, mixed nested structures, or arbitrary
container depth.

The nanobind binding now uses one recursive conversion path for Python input.
This matches Python's container model and maps directly to the recursive
container support already present in ``mc_rtc::Configuration``.

Behavior comparison
--------------------

The following table summarizes the migration-visible behavior.

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * - Operation
     - Former Cython binding
     - Nanobind binding
   * - Scalar input
     - Accepted bool, integer, floating-point, and string values.
     - Accepts bool, integer, floating-point, and string values through the
       recursive converter.
   * - Eigen and SVA input
     - Accepted the Eigen and SVA types implemented by ``from_``.
     - Accepts registered Eigen and SVA types before generic sequence handling.
   * - Lists
     - Accepted concrete Python lists and recursively converted their
       elements.
     - Accepts lists at arbitrary nesting depth.
   * - Tuples
     - Not accepted by the list conversion path.
     - Converts tuples to configuration arrays.
   * - Mappings
     - No dictionary conversion; a dictionary nested in a list failed.
     - Converts mappings with string keys to configuration objects recursively.
   * - Mixed nested containers
     - Supported only when every level matched the limited Cython conversion
       path.
     - Supports arbitrary combinations of mappings and sequences.
   * - Typed reads
     - Used ``to(type, default)`` and defaulted ``__call__`` conversions.
     - Provides ``get_<type>(key)``, ``to_<type>()``, and typed defaulted
       accessors.
   * - Structural reads
     - ``__call__(key)`` and ``__getitem__(index)`` returned
       ``Configuration`` wrappers.
     - Retains the same structural-node behavior.
   * - Defaults
     - The defaulted path returned the default for missing keys and conversion
       failures.
     - Missing-key defaults retain this behavior; a present value requested
       with an incompatible explicit type raises a conversion error.

Loading Python values
---------------------

Use ``Configuration.add`` and ``Configuration.push`` with normal Python
scalars, mappings, lists, tuples, NumPy values, and registered Eigen/SVA
values. Nested values are converted recursively.

.. code-block:: python

   config.add("name", "walking")
   config.add("enabled", True)
   config.add("limits", {"lower": -1.0, "upper": 1.0})
   config.add("samples", [0.0, 0.5, 1.0])

Mappings use string keys because configuration object keys are strings. A
mapping with a non-string key raises a conversion error instead of silently
coercing the key.

Complex nested example
----------------------

The following value contains a list of mappings and an Eigen-compatible
three-dimensional vector at each list element:

.. code-block:: python

   waypoints = [
       {"name": "left", "position": np.array([0.1, 0.2, 0.3])},
       {"name": "right", "position": np.array([0.4, 0.5, 0.6])},
   ]

Store it directly:

.. code-block:: python

   config.add("waypoints", waypoints)

The resulting configuration has the following YAML representation:

.. code-block:: yaml

   waypoints:
     - name: left
       position: [0.1, 0.2, 0.3]
     - name: right
       position: [0.4, 0.5, 0.6]

Read structural nodes first, then request native types explicitly:

.. code-block:: python

   waypoints_config = config("waypoints")
   first = waypoints_config[0]

   name = first.get_str("name")
   position = first.get_Vector3d("position")

Configuration storage is JSON/YAML-shaped and does not retain the original
C++ template type of an array. A three-element array therefore does not
identify itself as ``Eigen::Vector3d``. Explicit typed reads avoid ambiguous
shape-based inference between vectors, matrices, and ordinary numeric lists.

Reading values and handling defaults
------------------------------------

Use structural access when traversing nested objects and arrays:

.. code-block:: python

   controller = config("controller")
   gains = controller("gains")
   first_gain = gains[0].get_double()

Use typed accessors when the native C++ type matters:

.. code-block:: python

   mass = config.get_double("mass")
   pose = config.get_PTransformd("pose")
   direction = config.get_Vector3d("direction")

Use a default for an optional or missing key:

.. code-block:: python

   timeout = config("timeout", 1.0)

An incompatible present value is an error. This distinguishes a missing
optional setting from a configuration file containing a value of the wrong
type and prevents invalid data from being silently accepted.

Migration steps
---------------

1. Replace imports of the Cython extension with the nanobind ``mc_rtc``
   package.
2. Keep structural calls and indexing unchanged:
   ``config("section")`` and ``config["items"]`` continue to return
   ``Configuration`` nodes.
3. Pass nested Python dictionaries, lists, and tuples directly to
   ``add`` and ``push``. Remove hand-written loops that only existed to
   construct shallow Cython-compatible containers.
4. Replace generic conversions that depended on list defaults with explicit
   typed accessors such as ``get_Vector3d`` or ``get_PTransformd``.
5. Validate mapping keys as strings before constructing configuration data.
6. Handle conversion errors at the configuration boundary rather than
   relying on a default to hide an incompatible present value.

Compatibility notes
-------------------

* Lists and tuples are stored as configuration arrays; tuple identity is not
  preserved.
* Mapping keys must be strings.
* Structural reads remain compatible with the Cython binding.
* Native Eigen and SVA reads remain explicit because configuration storage does
  not retain C++ template type metadata.
* User-defined C++ types continue to use their registered configuration
  conversion hooks. Arbitrary Python classes are not implicitly converted.
* The recursive input path removes the former limitation to one generated
  vector layer and supports structures such as
  ``list[dict[str, numpy.ndarray]]`` without adding a new overload for each
  nesting depth.
