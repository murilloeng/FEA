#pragma once

//std
#include <vector>
#include <cstdio>
#include <cstdint>

namespace fea
{
	namespace draw
	{
		class Data;
		class Mesh;
	}
	namespace mesh
	{
		class Mesh;
	}
	namespace analysis
	{
		class Data;
		class Solver;
		class Assembler;
	}
}

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			class Joint
			{
			public:
				//constructors
				Joint(void);

				//destructor
				virtual ~Joint(void);

				//serialization
				void save(FILE*) const;

			protected:
				//analysis
				virtual void check(void);
				virtual void setup(void);
				virtual void start(void);
				virtual void update(void);
				virtual void restore(void);
				virtual void compute(analysis::Data&);
				virtual void create_constraints(void) const = 0;
				virtual void create_dependencies(void) const = 0;

				//draw
				virtual void draw_setup(draw::Data&) const = 0;
				virtual void draw_update(draw::Data&) const = 0;

				//link: rigid segment from the first node to the second one, in space
				void create_link(void) const;
				void draw_link_setup(draw::Data&) const;
				void draw_link_update(draw::Data&) const;

				//data
				uint32_t m_index;
				static Mesh* m_mesh;
				std::vector<uint32_t> m_nodes;
				std::vector<uint32_t> m_dof_indexes;

				//friends
				friend class fea::draw::Mesh;
				friend class fea::mesh::Mesh;
				friend class fea::analysis::Solver;
				friend class fea::analysis::Assembler;
			};
		}
	}
}