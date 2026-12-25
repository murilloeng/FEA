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
		namespace nodes
		{
			class Node;
		}
	}
	namespace analysis
	{
		class Data;
		class Assembler;
	}
}

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			class Element
			{
			protected:
				//constructor
				Element(void);

				//destructor
				virtual ~Element(void);

				//serialization
				virtual void save(FILE*) const;

			public:
				//data
				uint32_t index(void) const;
				uint32_t index_node(uint32_t) const;

				void append_node(uint32_t);
				nodes::Node* node(uint32_t) const;
				nodes::Node* node(uint32_t, uint32_t);
				virtual uint32_t force_set(void) const;
				virtual uint32_t dof_set(uint32_t) const = 0;

			protected:
				//analysis
				virtual void check(void);
				virtual void setup(void);
				virtual void update(void);
				virtual void restore(void);
				virtual void compute(analysis::Data&) = 0;
				virtual void compute_forces(double*, const double*);

				//draw
				virtual void draw_setup(draw::Data&) const;
				virtual void draw_update(draw::Data&) const;

				//data
				uint32_t m_index;
				static Mesh* m_mesh;
				std::vector<uint32_t> m_nodes;
				std::vector<uint32_t> m_dof_indexes;

				//friends
				friend class fea::draw::Mesh;
				friend class fea::mesh::Mesh;
				friend class fea::analysis::Assembler;
			};
		}
	}
}