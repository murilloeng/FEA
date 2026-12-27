//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Beam with a hinge around the z axis at its left end. A force in y, which grows until t = 1 and then stays constant, and
	a force in z, which vanishes at t = 2, are applied at its free end. The beam oscillates around the hinge as a pendulum
	with half turns, while it vibrates out of plane.
	Data and published curves: Le, Battini and Hjiaj, "Dynamics of 3D beam elements in a corotational context: a
	comparative study of established and new formulations", Finite Elem. Anal. Des. 61, 97-111, 2012, section 9.1.4. The
	curves were extracted from the vector figure 9.
	The rotational inertia of the paper is not the one of a section with these stiffnesses. The difference is given by a
	second layer of elements with rotational inertia and almost no stiffness or mass.
	Table 2 of the paper gives EA = GA = 1e4 and EI = GJ = 500 for this example, but its curves are only recovered
	with the EA = GA = 1e6 and EI = GJ = 1000 of the examples 1 and 5. The time step is the one of the paper, 0.2, which
	affects the results.
*/

//data
static const uint32_t ne = 10;
static const uint32_t ns = 150;
static const double F = 1.50e+01;
static const double L = 1.00e+01;
static const double T = 3.00e+01;
static const double J = 1.00e+01;
static const double EA = 1.00e+06;
static const double EI = 1.00e+03;

void test::beam3D::dynamic_nonlinear::rotating_beam(void)
{
	//data
	fea::Model model;
	sections::Generic beam, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, layer_material;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.shear_area(1, 2);
	beam.inertia(0, EI / EA);
	beam.inertia(1, EI / EA);
	beam.torsion_constant(EI / EA * 2);
	layer.inertia(0, 1);
	layer.inertia(1, 1);
	layer.area(1.00e-09);
	layer.shear_area(0, 1.00e-09);
	layer.shear_area(1, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(EA);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(J - EI / EA);
	//elements
	for(uint32_t i = 0; i < 2 * ne; i++)
	{
		const uint32_t j = i % ne;
		model.mesh()->create_element(fea::mesh::elements::Type::Beam3D, {j, j + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(i < ne ? &beam : &layer);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(i < ne ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_2, F);
	model.boundary()->load_case(0)->create_load_node(ne, dof::Translation_3, F);
	model.boundary()->load_case(0)->load_node(0)->time_function([](double t){ return fmin(t, 1); });
	model.boundary()->load_case(0)->load_node(1)->time_function([](double t){ return fmax(1 - fabs(t - 1), 0); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-05);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Beam 3D/Dynamic Nonlinear/Rotating Beam");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 3D/Dynamic Nonlinear/Rotating Beam/data.txt", {
		{ne, dof::Translation_1}, {ne, dof::Translation_2}, {ne, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Rotating Beam/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Beam 3D/Dynamic Nonlinear/Rotating Beam/published.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 3D/Dynamic Nonlinear/Rotating Beam/plot.gp");
}