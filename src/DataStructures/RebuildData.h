#pragma once
class RebuildData
{
public:
    virtual ~RebuildData() {};
    virtual bool is_leagal() = 0;
    virtual void release() = 0;
    virtual void clean_before_restock() = 0;
};
